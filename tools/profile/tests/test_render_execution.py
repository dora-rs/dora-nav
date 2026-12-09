"""render.py --execution PROFILE: a robot's execution /2 render from its /2 profile, written beside its /1 render.

Package robots, both kinds: hunter-se-dora-node's agilex_hunter_se (Ackermann, rslidar + WIT; DORA_HUNTER_ROOT) and
the stand-in Tracer package's agilex_tracer_mini (differential, never reverses, one Livox Mid-360 node is the lidar and
its IMU; tests/execution_v2/packages/tracer_mini_standin), each with its example profile in tests/execution_v2/profiles/
and the synthetic site sim_box_3p2x4p6. Offline: nothing runs, nothing outside tmp_path is written."""
import hashlib
import json
import os
import re
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "tools" / "profile"))
sys.path.insert(0, str(ROOT / "tests"))
import render  # noqa: E402
from runtime_v2.env_paths import require  # noqa: E402

HUNTER = Path(require("DORA_HUNTER_ROOT", module=True))
TRACER = ROOT / "tests/execution_v2/packages/tracer_mini_standin"
PROFILES = ROOT / "tests/execution_v2/profiles"
SITE = "sim_box_3p2x4p6"
ROBOTS = {"hunter": ("agilex_hunter_se", HUNTER, "hunter", "hunter-nav"),
          "tracer": ("agilex_tracer_mini", TRACER, "tracer", "tracer-nav")}


def cli(ws, which, *extra, profile=True):
    robot, package, _, _ = ROBOTS[which]
    argv = ["--repo", str(ROOT), "--robot", robot, "--site", SITE, "--package", str(package),
            "--workspace", str(ws), *extra]
    if profile:
        argv += ["--execution", str(PROFILES / (robot + ".yaml"))]
    return render.main(argv)


def tree(path):
    """{relative file: (bytes, mtime_ns)} under path."""
    out = {}
    for d, _, names in os.walk(path):
        for n in names:
            p = os.path.join(d, n)
            out[os.path.relpath(p, path)] = (Path(p).read_bytes(), os.stat(p).st_mtime_ns)
    return out


def app(ws, which, execution=True):
    _, _, apps_dir, name = ROBOTS[which]
    d = Path(ws) / "apps" / (apps_dir + ("-execution" if execution else ""))
    return d, d / (name + ("-execution" if execution else "") + ".gen.yml")


def nodes_of(flow):
    return {n["id"]: n for n in yaml.safe_load(flow.read_text())["nodes"]}


def gen_json(d, name):
    return json.loads((d / "gen" / name).read_text())


def normalized_digest(directory, ws, package):
    """sha256 over the render's files by relative name, with the host's paths (this tree, the package, the workspace)
    and the render id (a digest over them) replaced: the same render on any host gives the same digest."""
    h = hashlib.sha256()
    for name, (data, _) in sorted(tree(directory).items()):
        text = data.decode().replace(str(ws), "<workspace>").replace(str(package), "<package>").replace(str(ROOT),
                                                                                                      "<core>")
        text = re.sub(r"(render id: |RENDER_ID=)[0-9a-f]{16}", r"\1<id>", text)     # a sha over the paths too
        h.update(name.encode() + b"\0" + text.encode() + b"\0")
    return h.hexdigest()


# --- what a /2 render is ---------------------------------------------------------------------------------------------

@pytest.mark.parametrize("which", ["hunter", "tracer"])
def test_execution_render_is_its_own_app_beside_the_v1_render(tmp_path, which):
    ws = tmp_path / "ws"
    assert cli(ws, which, profile=False) == 0
    before = tree(ws)
    assert cli(ws, which) == 0
    after = tree(ws)
    assert {k: v for k, v in after.items() if k in before} == before      # every /1 file: same bytes, never rewritten
    d, flow = app(ws, which)
    added = {os.path.join(ws, k) for k in after.keys() - before.keys()}
    assert added and all(p.startswith(str(d) + os.sep) for p in added)    # all of the /2 render is in its own app dir
    assert flow.is_file() and not (d / "gen" / "bringup.env").exists()    # autostart.sh never starts it


@pytest.mark.parametrize("which", ["hunter", "tracer"])
def test_execution_dataflow_is_the_wired_v2_graph(tmp_path, which):
    ws = tmp_path / "ws"
    assert cli(ws, which) == 0
    d, flow = app(ws, which)
    text = flow.read_text()
    assert "# render id: " in text and "execution /2" in text and "autostart.sh" in text
    # Only the chassis is simulated: the sensor drivers run on the robot's devices (independent review, Minor).
    assert "never the base" in text and "do not start it while the robot's /1 render runs" in text
    by = nodes_of(flow)
    manifest = gen_json(d, "source_manifest.json")
    p = yaml.safe_load((PROFILES / (ROBOTS[which][0] + ".yaml")).read_text())
    b = p["bindings"]
    assert manifest["nodes"].keys() <= by.keys()
    for name in manifest["nodes"]:                    # every source node bound at startup, from its own gen/ files
        node = by[name]
        assert node["restart_policy"] == "never"
        assert node["env"]["NAV_SOURCE_CONFIG"] == "gen/source.%s.json" % name
        assert node["env"]["NAV_SOURCE_BINDING"] == "gen/binding.%s.json" % name
        assert (d / node["env"]["NAV_SOURCE_CONFIG"]).is_file() and (d / node["env"]["NAV_SOURCE_BINDING"]).is_file()
    nav, gate, chassis = by[b["backend"]], by[b["gate"]], by[b["driver"]]
    assert {"execution_control", "source_control"} <= set(nav["outputs"])
    assert gate["inputs"]["execution_control"] == b["backend"] + "/execution_control" and "arm" not in gate["inputs"]
    assert chassis["inputs"]["feedback_imu"] == b["imu"] + "/imu_execution"
    assert nav["env"]["NAV_EXECUTION_CONFIG"] == "gen/nav_execution.json"
    for estimator in ("super_lio", "hdl"):
        assert by[estimator]["inputs"]["pointcloud_execution"] == b["lidar"] + "/pointcloud_execution"
        assert by[estimator]["inputs"]["imu"] == b["imu"] + "/imu"
    assert gen_json(d, "cmd_gate.json")["execution"]["protocol"] == "nav-exec/2"
    assert gen_json(d, "chassis.json")["execution"]["source_binding"]["node_id"] == b["driver"]
    assert gen_json(d, "nav_execution.json")["protocol"] == "nav-exec/2"
    assert gen_json(d, "hdl.json")["scan_matching"]["time_offset"] == 0.0    # the source-mode module patch
    assert gen_json(d, "gateway_execution.json")["execution"]["manifest_sha256"] == hashlib.sha256(
        json.dumps(manifest, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()).hexdigest()


def test_tracer_is_differential_with_one_livox_node(tmp_path):
    ws = tmp_path / "ws"
    assert cli(ws, "tracer") == 0
    d, flow = app(ws, "tracer")
    by = nodes_of(flow)
    assert "imu" not in by and {"pointcloud_execution", "imu_execution", "source_reply"} <= set(by["livox"]["outputs"])
    assert gen_json(d, "source_manifest.json")["nodes"]["livox"]["source_ids"] == ["livox", "livox_imu"]
    assert gen_json(d, "source.livox.json")["frame"] == "livox_frame"
    authority = gen_json(d, "chassis.json")["execution"]["authority"]
    assert authority["max_reverse"] == 0 and "wheelbase" not in authority and "max_inner_steer" not in authority
    window = gen_json(d, "cmd_gate.json")["execution"]["window"]
    assert window["sources"]["system"]["max_gap_ns"] == "300000000"           # 5 Hz system feedback (O8)
    assert window["sources"]["yaw_motion"]["source_id"] == "livox_imu"


@pytest.mark.parametrize("which", ["hunter", "tracer"])
def test_configs_only_writes_the_v2_configs_into_out(tmp_path, which):
    out = tmp_path / "out"
    assert cli(tmp_path / "ws", which, "--configs-only", "--out", str(out)) == 0
    names = set(os.listdir(out))
    assert {"cmd_gate.json", "chassis.json", "nav_execution.json", "source_manifest.json"} <= names
    assert not any(n.endswith(".gen.yml") or n == "bringup.env" for n in names)
    assert not (tmp_path / "ws" / "apps").exists()


# --- pinned: the /1 render did not change, the /2 render is the reviewed one -------------------------------------------
# Digests of normalized_digest(); the /1 values are those of feature/hunter-se 0f342572 (before --execution existed),
# with hunter-se-dora-node 61dfbc7 (DORA_HUNTER_ROOT's default) and this tree's stand-in package.
V1 = {"hunter": "064411e00c94567c3f7713780b1ec2ba19e78dfa01a0cf075ca1deff692ca5c5",
      "tracer": "3938e895057673cff10aac8814d17f44a96d3875ec4bfcc1f11b465da83892ff"}
V2 = {"hunter": "5b579ff2fbf4cf74ca66040ce4afd9817f97ef858cf1da26201eff6e113de55b",
      "tracer": "f06d04939b69333862ed09f5f0cc6aedbbde197a687682d612f0c32b1da60644"}   # window_ns 190 ms (2026-12-09)


@pytest.mark.parametrize("which", ["hunter", "tracer"])
def test_v1_render_is_unchanged(tmp_path, which):
    if which == "hunter" and not (HUNTER / ".git").exists():
        pytest.skip("DORA_HUNTER_ROOT is not a checkout")
    ws = tmp_path / "ws"
    assert cli(ws, which, profile=False) == 0
    assert normalized_digest(app(ws, which, execution=False)[0], ws, ROBOTS[which][1]) == V1[which]


@pytest.mark.parametrize("which", ["hunter", "tracer"])
def test_v2_render_is_pinned(tmp_path, which):
    ws = tmp_path / "ws"
    assert cli(ws, which) == 0
    assert normalized_digest(app(ws, which)[0], ws, ROBOTS[which][1]) == V2[which]


# --- refusals: one line on stderr, exit 2, nothing written --------------------------------------------------------------

def test_execution_goes_with_the_nav_flow_only(tmp_path, capsys):
    with pytest.raises(SystemExit) as e:
        render.main(["--repo", str(ROOT), "--robot", "agilex_tracer_mini", "--package", str(TRACER), "--workspace",
                     str(tmp_path), "--flow", "mapping", "--map-dir", str(tmp_path / "map"),
                     "--execution", str(PROFILES / "agilex_tracer_mini.yaml")])
    assert e.value.code == 2 and "--execution goes with the nav flow only" in capsys.readouterr().err


@pytest.mark.parametrize("content,reason", [(None, "cannot read"), ("- a\n- b\n", "expected a mapping"),
                                            ("a: [\n", "not YAML")])
def test_execution_profile_must_be_a_readable_mapping(tmp_path, capsys, content, reason):
    profile = tmp_path / "exec.yaml"
    if content is not None:
        profile.write_text(content)
    robot, package, _, _ = ROBOTS["tracer"]
    assert render.main(["--repo", str(ROOT), "--robot", robot, "--site", SITE, "--package", str(package),
                        "--workspace", str(tmp_path / "ws"), "--execution", str(profile)]) == 2
    err = capsys.readouterr().err
    assert "--execution" in err and reason in err and len(err.strip().splitlines()) == 1
    assert not (tmp_path / "ws").exists()


def test_a_profile_of_another_robot_is_refused(tmp_path, capsys):
    robot, package, _, _ = ROBOTS["hunter"]
    assert render.main(["--repo", str(ROOT), "--robot", robot, "--site", SITE, "--package", str(package),
                        "--workspace", str(tmp_path / "ws"),
                        "--execution", str(PROFILES / "agilex_tracer_mini.yaml")]) == 2
    err = capsys.readouterr().err
    assert "execution /2" in err and "agilex_tracer_mini.yaml" in err
    assert not (tmp_path / "ws").exists()


def test_a_profile_whose_nodes_are_not_in_the_graph_is_refused(tmp_path, capsys):
    p = yaml.safe_load((PROFILES / "agilex_tracer_mini.yaml").read_text())
    p["bindings"]["tracker"] = "no_such_tracker"
    p["source_templates"]["no_such_tracker"] = p["source_templates"].pop("pure_pursuit")
    profile = tmp_path / "exec.yaml"
    profile.write_text(yaml.safe_dump(p))
    robot, package, _, _ = ROBOTS["tracer"]
    assert render.main(["--repo", str(ROOT), "--robot", robot, "--site", SITE, "--package", str(package),
                        "--workspace", str(tmp_path / "ws"), "--execution", str(profile)]) == 2
    assert "execution /2" in capsys.readouterr().err
    assert not (tmp_path / "ws").exists()
