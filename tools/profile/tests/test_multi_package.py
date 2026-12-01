"""Several packages in one render (nav modules P1b, Task 5; spec 8.1a): the robot, chassis and lidar drivers in one
package and a localization module in another; search order, no duplicate names, node paths relative to the providing
package, `depends`, per-package provenance, prefixed package types."""
import os
import shutil
import subprocess
import sys

import pytest
import yaml

from profile_lib.assemble import assemble_configs, assemble_dataflow
from profile_lib.layout import PACKAGE_MANIFEST, Layout
from profile_lib.schema import ProfileError
from profile_lib.types import load_types
from test_sensors_pipeline import FRONT, REPO, make_pkg, manifest, nodes, profiles

HERE = os.path.dirname(os.path.abspath(__file__))
RENDER = os.path.join(REPO, "tools", "profile", "render.py")
sys.path.insert(0, os.path.join(REPO, "tools", "conformance"))


DEPENDS_ON_ANOTHER_COMMIT = "depends: [{package: loc-pkg, commit: \"%s\"}]\n" % ("1" * 40)


def split(tmp_path, manifest_b=manifest("loc-pkg"), manifest_a=None):
    """Package A (make_pkg: robot twod_bot, rplidar driver; test_loc moved out) and package B (module test_loc)."""
    layout = make_pkg(tmp_path / "a", {"lidar2d": FRONT}, {"localization": "test_loc"})
    a = layout.package
    b = str(tmp_path / "b")
    os.makedirs(os.path.join(b, "modules", "_catalog"))
    os.makedirs(os.path.join(b, "config"))
    shutil.move(os.path.join(a, "modules", "_catalog", "test_loc.yaml"), os.path.join(b, "modules", "_catalog"))
    shutil.move(os.path.join(a, "config", "test_loc_default.json"), os.path.join(b, "config"))
    with open(os.path.join(b, PACKAGE_MANIFEST), "w") as f:
        f.write(manifest_b)
    if manifest_a is not None:
        with open(os.path.join(a, PACKAGE_MANIFEST), "w") as f:
            f.write(manifest_a)
    return a, b, str(tmp_path / "ws")


def test_two_packages_render(tmp_path):
    a, b, ws = split(tmp_path)
    layout = Layout(REPO, [a, b], ws)
    assert layout.packages == (a, b) and layout.package == a
    assert layout.roots() == [a, b, REPO]
    assert layout.module("test_loc")[1] == b and layout.driver("rplidar_a2m8")[1] == a
    robot, site = profiles(layout)
    n = nodes(assemble_dataflow(robot, site, layout))
    assert n["lidar2d"]["path"] == os.path.join(a, "build", "rplidar", "rplidar_dora_node")   # relative to A
    assert n["test_loc"]["path"] == os.path.join(b, "build", "test_loc")                      # relative to B
    cfg = assemble_configs(robot, site, {}, layout)
    assert cfg["test_loc.json"]["window"] == 5                  # B's default file, read from B
    assert cfg["lidar2d.json"]["baud"] == 115200                # A's


def test_one_package_is_a_tuple_of_one(tmp_path):
    a, _, ws = split(tmp_path)
    for given in (a, [a]):
        assert Layout(REPO, given, ws).packages == (a,)
    none = Layout(REPO)
    assert none.packages == () and none.package is None and none.roots() == [REPO]


def test_same_module_in_two_packages_is_an_error(tmp_path):
    a, b, ws = split(tmp_path)
    shutil.copy(os.path.join(b, "modules", "_catalog", "test_loc.yaml"), os.path.join(a, "modules", "_catalog"))
    with pytest.raises(ProfileError) as e:
        Layout(REPO, [a, b], ws).module("test_loc")
    assert a in str(e.value) and b in str(e.value) and "shadow" in str(e.value)


def test_same_driver_in_two_packages_names_every_root(tmp_path):
    a, b, ws = split(tmp_path)
    os.makedirs(os.path.join(b, "robots", "_drivers"))
    shutil.copy(os.path.join(a, "robots", "_drivers", "rplidar_a2m8.yaml"), os.path.join(b, "robots", "_drivers"))
    with pytest.raises(ProfileError) as e:
        Layout(REPO, [a, b], ws).driver("rplidar_a2m8")
    assert a in str(e.value) and b in str(e.value)


def test_missing_dependency_is_an_error(tmp_path):
    a, b, ws = split(tmp_path, manifest_a=manifest("test-pkg", "depends: [{package: loc-pkg, commit: abc}]\n"))
    with pytest.raises(ProfileError) as e:
        Layout(REPO, a, ws)
    assert "loc-pkg" in str(e.value) and "not given" in str(e.value)
    Layout(REPO, [a, b], ws)                                    # given: fine


def _git_package(path, manifest):
    os.makedirs(path)
    with open(os.path.join(path, PACKAGE_MANIFEST), "w") as f:
        f.write(manifest)
    env = dict(os.environ, GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@t", GIT_COMMITTER_NAME="t",
               GIT_COMMITTER_EMAIL="t@t")
    for cmd in (["init", "-q"], ["add", PACKAGE_MANIFEST], ["commit", "-q", "-m", "x"]):
        subprocess.run(["git", "-C", path] + cmd, check=True, env=env, stdout=subprocess.DEVNULL)
    return subprocess.check_output(["git", "-C", path, "rev-parse", "HEAD"], text=True).strip()


def test_dependency_commit_mismatch_is_a_warning(tmp_path):
    b = str(tmp_path / "b")
    head = _git_package(b, manifest("loc-pkg"))
    a = str(tmp_path / "a")
    os.makedirs(a)
    ws = str(tmp_path / "ws")

    def with_dep(commit):
        with open(os.path.join(a, PACKAGE_MANIFEST), "w") as f:
            f.write(manifest("robot-pkg", "depends: [{package: loc-pkg, commit: \"%s\"}]\n" % commit))
        return Layout(REPO, [a, b], ws)
    assert with_dep(head).warnings == []
    assert with_dep(head[:10]).warnings == []                   # a short sha is a prefix of the head
    lay = with_dep("0" * 40)
    assert len(lay.warnings) == 1 and "loc-pkg" in lay.warnings[0] and head in lay.warnings[0]


def test_dependency_warning_reaches_render_stderr_and_the_report(tmp_path):
    a, b, ws = split(tmp_path, manifest_a=manifest("test-pkg", DEPENDS_ON_ANOTHER_COMMIT))
    _git_package_in_place(b)
    p = subprocess.run([sys.executable, RENDER, "--robot", "twod_bot", "--site", "garage_20261121", "--package", a,
                        "--package", b, "--workspace", ws, "--configs-only", "--out", str(tmp_path / "out")],
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    assert p.returncode == 0, p.stdout + p.stderr
    assert "warning" in p.stderr and "loc-pkg" in p.stderr


def _git_package_in_place(path):
    env = dict(os.environ, GIT_AUTHOR_NAME="t", GIT_AUTHOR_EMAIL="t@t", GIT_COMMITTER_NAME="t",
               GIT_COMMITTER_EMAIL="t@t")
    for cmd in (["init", "-q"], ["add", "."], ["commit", "-q", "-m", "x"]):
        subprocess.run(["git", "-C", path] + cmd, check=True, env=env, stdout=subprocess.DEVNULL)


def test_package_type_without_prefix_is_an_error(tmp_path):
    root = tmp_path / "pkg"
    (root / "types").mkdir(parents=True)
    (root / PACKAGE_MANIFEST).write_text(manifest("my-pkg"))
    entry = {"name": "esdf/v1", "encoding": "json", "clock": "proc", "frame": None, "doc": "d.md", "summary": "s"}
    (root / "types" / "types.yaml").write_text(yaml.safe_dump({"types": [entry]}))
    with pytest.raises(ProfileError, match="prefix|must start with 'my_pkg\\.'"):
        load_types([str(root), REPO])
    entry["name"] = "my_pkg.esdf/v1"
    (root / "types" / "types.yaml").write_text(yaml.safe_dump({"types": [entry]}))
    assert "my_pkg.esdf/v1" in load_types([str(root), REPO])


def test_provenance_lists_every_package(tmp_path):
    from conflib.report import packages_provenance
    a, b, ws = split(tmp_path)
    _git_package_in_place(b)
    prov = packages_provenance(Layout(REPO, [a, b], ws))
    assert [p["package"] for p in prov] == ["test-pkg", "loc-pkg"] and [p["path"] for p in prov] == [a, b]
    assert prov[0]["git_head"] is None and len(prov[1]["git_head"]) == 40 and prov[1]["dirty"] == []
    one = packages_provenance(Layout(REPO, a, ws))
    assert isinstance(one, list) and len(one) == 1


def test_single_package_cli_unchanged(tmp_path):
    a, b, ws = split(tmp_path)
    shutil.move(os.path.join(b, "modules", "_catalog", "test_loc.yaml"), os.path.join(a, "modules", "_catalog"))
    shutil.move(os.path.join(b, "config", "test_loc_default.json"), os.path.join(a, "config"))
    p = subprocess.run([sys.executable, RENDER, "--robot", "twod_bot", "--site", "garage_20261121", "--package", a,
                        "--workspace", ws, "--configs-only", "--out", str(tmp_path / "out")],
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    assert p.returncode == 0, p.stdout + p.stderr


def test_provides_modules_must_exist_in_that_package(tmp_path):
    a, b, ws = split(tmp_path, manifest_b=manifest("loc-pkg", "provides: {modules: [test_loc]}\n"))
    assert Layout(REPO, [a, b], ws).warnings == []
    with open(os.path.join(b, PACKAGE_MANIFEST), "w") as f:
        f.write(manifest("loc-pkg", "provides: {modules: [test_loc, ghost]}\n"))
    with pytest.raises(ProfileError) as e:
        Layout(REPO, [a, b], ws)
    assert "ghost" in str(e.value) and PACKAGE_MANIFEST in str(e.value)
    with open(os.path.join(a, PACKAGE_MANIFEST), "w") as f:       # listed, but only in the other package
        f.write(manifest("test-pkg", "provides: {modules: [test_loc]}\n"))
    with open(os.path.join(b, PACKAGE_MANIFEST), "w") as f:
        f.write(manifest("loc-pkg"))
    with pytest.raises(ProfileError, match="test_loc"):
        Layout(REPO, [a, b], ws)


def test_unlisted_module_is_a_warning(tmp_path):
    a, b, ws = split(tmp_path, manifest_b=manifest("loc-pkg", "provides: {modules: []}\n"))
    w = Layout(REPO, [a, b], ws).warnings
    assert len(w) == 1 and "test_loc" in w[0] and "not listed" in w[0]


# the manifest is read first by layout.read_manifest (R1), so its messages: "(file): invalid YAML", "(file): top level"
@pytest.mark.parametrize("text,reason", [("package: [unclosed\n", "(file): invalid YAML"),
                                         ("- a\n- b\n", "(file): top level must be a mapping"),
                                         ("just text\n", "(file): top level must be a mapping")])
def test_malformed_package_manifest_is_an_error(tmp_path, text, reason):
    a, b, ws = split(tmp_path, manifest_a=text)
    with pytest.raises(ProfileError) as e:
        Layout(REPO, [a, b], ws)
    assert str(e.value).startswith(os.path.join(a, PACKAGE_MANIFEST) + ": " + reason), str(e.value)


def test_root_without_a_manifest_file_keeps_its_directory_name(tmp_path):
    a, b, ws = split(tmp_path)
    bare = tmp_path / "bare"
    bare.mkdir()
    assert Layout(REPO, [a, b], ws).package_name(str(bare)) == "bare"


def test_dependency_warning_is_printed_before_a_render_error(tmp_path):
    a, b, ws = split(tmp_path, manifest_a=manifest("test-pkg", DEPENDS_ON_ANOTHER_COMMIT))
    _git_package_in_place(b)
    p = subprocess.run([sys.executable, RENDER, "--robot", "twod_bot", "--site", "no_such_site", "--package", a,
                        "--package", b, "--workspace", ws, "--configs-only", "--out", str(tmp_path / "out")],
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    assert p.returncode == 2, p.stdout + p.stderr
    lines = p.stderr.splitlines()
    assert "warning" in lines[0] and "loc-pkg" in lines[0] and "warning" not in lines[-1], p.stderr
