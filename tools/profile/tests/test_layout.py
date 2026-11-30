"""Robot packages outside the tree (profile_lib/layout.py; plan docs/superpowers/plans/2026-11-29-robot-package-plan.md):
lookup package-first, no shadowing, renders into a workspace with absolute node paths, the tree never written."""
import json
import os
import shutil

import pytest
import yaml

from profile_lib.layout import PACKAGE_MANIFEST, Layout, as_layout
from profile_lib.schema import ProfileError
from render import load_profiles, main as render_main, render_outputs

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


MANIFEST = """manifest_version: 1
package: test-pkg
requires:
  robot_profile: ">=1.0,<2"
  driver_description: ">=1.0,<2"
  chassis_contract: ">=1.0,<2"
  sensor_formats: [XYZITRR]
"""


def make_package(tmp_path, driver="pkg_base", robot="pkgbot", node_path="pkgbot_node/chassis_node.py"):
    """A small robot package: the Hunter's profile and driver under new names, every path relative to the package."""
    pkg = tmp_path / "pkg"
    (pkg / "robots" / robot).mkdir(parents=True)
    (pkg / "robots" / "_drivers").mkdir(parents=True)
    (pkg / "sites" / "pkgsite").mkdir(parents=True)
    (pkg / PACKAGE_MANIFEST).write_text(MANIFEST)
    r = yaml.safe_load(open(os.path.join(REPO, "robots", "hunter_se", "robot.yaml")))
    r.update(robot=robot, robot_id=robot, apps_dir=robot, dataflow_name=robot + "-nav")
    r["chassis"]["driver"] = driver
    yaml.safe_dump(r, open(str(pkg / "robots" / robot / "robot.yaml"), "w"))
    k = yaml.safe_load(open(os.path.join(REPO, "robots", "hunter_se", "kit.yaml")))
    k["robot"] = robot
    yaml.safe_dump(k, open(str(pkg / "robots" / robot / "kit.yaml"), "w"))
    d = yaml.safe_load(open(os.path.join(REPO, "robots", "_drivers", "hunter_v2.yaml")))
    d["name"] = driver
    d["node"]["path"] = node_path
    d["config"]["default"] = "config/pkg_default.json"
    d["double"]["program"] = "double/fake_base.py"
    yaml.safe_dump(d, open(str(pkg / "robots" / "_drivers" / (driver + ".yaml")), "w"))
    (pkg / "config").mkdir()
    cfg = json.load(open(os.path.join(REPO, "modules", "chassis", "hunter_dora", "config", "hunter_v2_default.json")))
    cfg["stop_hold_s"] = 0.4                        # a package value, to see that its default was read
    json.dump(cfg, open(str(pkg / "config" / "pkg_default.json"), "w"))
    for f in ("map.pcd", "map.pgm", "map.yaml"):
        shutil.copy(os.path.join(REPO, "sites", "sim_box_3p2x4p6", f), str(pkg / "sites" / "pkgsite" / f))
    s = yaml.safe_load(open(os.path.join(REPO, "sites", "sim_box_3p2x4p6", "site.yaml")))
    s["site"] = "pkgsite"
    yaml.safe_dump(s, open(str(pkg / "sites" / "pkgsite" / "site.yaml"), "w"))
    return str(pkg)


def nodes(text):
    return {n["id"]: n for n in yaml.safe_load(text)["nodes"]}


def tree_snapshot():
    """Every file under the tree's apps/ with its mtime: a package render must not touch it."""
    out = {}
    for root, _, files in os.walk(os.path.join(REPO, "apps")):
        for f in files:
            p = os.path.join(root, f)
            out[p] = os.stat(p).st_mtime_ns
    return out


def test_layout_without_package_is_the_tree():
    layout = as_layout(REPO)
    assert layout == REPO and not layout.external and layout.roots() == [REPO]
    assert layout.robot("tracer_mini") == (os.path.join(REPO, "robots", "tracer_mini", "robot.yaml"), REPO)
    assert layout.display(os.path.join(REPO, "robots", "_drivers", "x.yaml")) == "robots/_drivers/x.yaml"
    assert as_layout(layout) is layout


def test_package_first_then_tree(tmp_path):
    pkg = make_package(tmp_path)
    layout = Layout(REPO, pkg, str(tmp_path / "ws"))
    assert layout.robot("pkgbot")[1] == pkg and layout.driver("pkg_base")[1] == pkg
    assert layout.driver("rslidar_helios16p")[1] == REPO       # the tree's sensor driver, reused
    assert layout.site("sim_box_3p2x4p6")[1] == REPO and layout.site("pkgsite")[1] == pkg
    assert layout.kit("pkgbot") == os.path.join(pkg, "robots", "pkgbot", "kit.yaml")
    assert layout.apps("pkgbot") == os.path.join(str(tmp_path / "ws"), "apps", "pkgbot")


@pytest.mark.parametrize("kwargs,words", [
    ({"package": "PKG"}, ["needs --workspace"]),
    ({"package": "NOMANIFEST", "workspace": "WS"}, [PACKAGE_MANIFEST]),
    ({"workspace": "INTREE"}, ["inside the Dora Nav tree"]),
])
def test_bad_layouts_are_refused(tmp_path, kwargs, words):
    pkg = make_package(tmp_path)
    bare = tmp_path / "bare"
    bare.mkdir()
    sub = {"PKG": pkg, "NOMANIFEST": str(bare), "WS": str(tmp_path / "ws"), "INTREE": os.path.join(REPO, "apps", "x")}
    with pytest.raises(ProfileError) as e:
        Layout(REPO, **{k: sub[v] for k, v in kwargs.items()})
    for w in words:
        assert w in str(e.value)


@pytest.mark.parametrize("kind,name", [("driver", "hunter_v2"), ("robot", "hunter_se")])
def test_a_package_may_not_shadow_the_tree(tmp_path, kind, name):
    pkg = make_package(tmp_path, **({"driver": name} if kind == "driver" else {"robot": name}))
    layout = Layout(REPO, pkg, str(tmp_path / "ws"))
    with pytest.raises(ProfileError, match="may not shadow"):
        getattr(layout, kind)(name)


def test_package_render_into_workspace(tmp_path):
    pkg, ws = make_package(tmp_path), str(tmp_path / "ws")
    before = tree_snapshot()
    rc = render_main(["--robot", "pkgbot", "--site", "pkgsite", "--repo", REPO, "--package", pkg, "--workspace", ws])
    assert rc == 0
    assert tree_snapshot() == before                                    # the tree's apps/ untouched
    app = os.path.join(ws, "apps", "pkgbot")
    n = nodes(open(os.path.join(app, "pkgbot-nav.gen.yml")).read())
    assert n["base"]["path"] == os.path.join(pkg, "pkgbot_node", "chassis_node.py")        # relative to the package
    assert n["rslidar"]["path"] == os.path.join(REPO, "build", "modules", "drivers", "rslidar_sdk", "rslidar_dora_node")
    assert n["super_lio"]["path"] == os.path.join(REPO, "build", "modules", "odometry", "super_lio_dora",
                                                  "super_lio_dora_node")
    assert n["navcmd"]["path"] == os.path.join(REPO, "modules", "interface", "nav_command", "nav_command.py")
    assert n["nav_logger"]["path"] == os.path.join(REPO, "apps", "common", "nav_logger.py")
    for node in n.values():                                             # nothing relative is left
        assert os.path.isabs(node["path"]) or "/" not in node["path"], (node["id"], node["path"])
    assert n["base"]["args"] == "gen/chassis.json"                      # configs stay next to the dataflow
    chassis = json.load(open(os.path.join(app, "gen", "chassis.json")))
    assert chassis["stop_hold_s"] == 0.4 and chassis["port"] == "can0"  # the package's default, the profile's params
    bridge = json.load(open(os.path.join(app, "gen", "bridge.json")))
    assert bridge["map_pcd"] == os.path.join(pkg, "sites", "pkgsite", "map.pcd")
    assert open(os.path.join(app, "gen", "bringup.env")).read().count("DATAFLOW_NAME=pkgbot-nav") == 1


def test_bare_command_node_path_stays_for_path_lookup(tmp_path):
    pkg = make_package(tmp_path, node_path="pkgbot-chassis")                  # a pip-installed entry point
    layout = Layout(REPO, pkg, str(tmp_path / "ws"))
    _, files, _ = render_outputs(layout, "pkgbot", "pkgsite", {})
    text = dict(files)[os.path.join(str(tmp_path / "ws"), "apps", "pkgbot", "pkgbot-nav.gen.yml")]
    assert nodes(text)["base"]["path"] == "pkgbot-chassis"


def test_tree_robot_into_a_workspace_gets_absolute_paths_and_same_configs(tmp_path):
    ws = str(tmp_path / "ws")
    layout = Layout(REPO, workspace=ws)
    _, files, _ = render_outputs(layout, "tracer_mini", "garage_20261121", {})
    out = dict(files)
    n = nodes(out[os.path.join(ws, "apps", "tracer", "tracer-nav.gen.yml")])
    for node in n.values():
        assert os.path.isabs(node["path"]), (node["id"], node["path"])
    _, tree_files, _ = render_outputs(REPO, "tracer_mini", "garage_20261121", {})
    tree = {os.path.relpath(p, os.path.join(REPO, "apps", "tracer")): t for p, t in tree_files}
    for p, t in out.items():
        rel = os.path.relpath(p, os.path.join(ws, "apps", "tracer"))
        if rel.startswith("gen" + os.sep) and not rel.endswith("bringup.env"):
            assert t == tree[rel], rel                                  # node configs identical to the tree's render


def test_load_profiles_names_must_match_their_directory_in_a_package(tmp_path):
    pkg = make_package(tmp_path)
    p = os.path.join(pkg, "robots", "pkgbot", "robot.yaml")
    r = yaml.safe_load(open(p))
    r["robot"] = "other"
    yaml.safe_dump(r, open(p, "w"))
    with pytest.raises(ProfileError, match="does not match its directory"):
        load_profiles(Layout(REPO, pkg, str(tmp_path / "ws")), "pkgbot", "pkgsite")
