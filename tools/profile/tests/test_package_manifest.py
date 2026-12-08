"""The robot package manifest 1.0 (R1; docs/INTEGRATION.md section 9, profile_lib/layout.read_manifest): read and
checked against contracts/versions.yaml when the Layout is made, before any profile, site or driver file of the
package is parsed; the old format (dora_nav: {commit}) still read, with a warning."""
import json
import os
import re
import subprocess
import sys

import pytest
import yaml

from profile_lib import layout as layout_mod
from profile_lib.layout import PACKAGE_MANIFEST, Layout, read_manifest
from profile_lib.schema import ProfileError

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
RENDER = os.path.join(REPO, "tools", "profile", "render.py")
RUN = os.path.join(REPO, "tools", "conformance", "run.py")
sys.path.insert(0, HERE)
from test_layout import MANIFEST, make_package  # noqa: E402

NEWER = ("hunter-se-dora-node requires robot_profile >=1.6,<2; this Dora Nav provides robot_profile 1.5 "
         "(contracts/versions.yaml). Use a newer Dora Nav or an older package.")


def write_manifest(pkg, data):
    path = os.path.join(pkg, PACKAGE_MANIFEST)
    with open(path, "w") as f:
        f.write(data if isinstance(data, str) else yaml.safe_dump(data))
    return path


def manifest(**over):
    m = yaml.safe_load(MANIFEST)
    m["package"] = "hunter-se-dora-node"
    for k, v in over.items():
        if v is None:
            m.pop(k, None)
        else:
            m[k] = v
    return m


def future_package(tmp_path):
    """A package from a later Dora Nav: needs robot_profile 1.6 and its robot uses a field 1.5 does not have."""
    pkg = make_package(tmp_path)
    write_manifest(pkg, manifest(requires={"robot_profile": ">=1.6,<2", "driver_description": ">=1.0,<2"}))
    rpath = os.path.join(pkg, "robots", "pkgbot", "robot.yaml")
    r = yaml.safe_load(open(rpath))
    r["obstacles"]["future_field"] = 0.3                         # unknown to robot_profile 1.5
    yaml.safe_dump(r, open(rpath, "w"))
    return pkg


def test_the_1_0_manifest_is_read(tmp_path):
    pkg = make_package(tmp_path)
    lay = Layout(REPO, pkg, str(tmp_path / "ws"))
    m = lay.manifest
    assert m["manifest_version"] == "1.0" and m["package"] == "test-pkg" and lay.warnings == []
    assert m["requires"] == {"robot_profile": ">=1.0,<2", "driver_description": ">=1.0,<2",
                             "chassis_contract": ">=1.0,<2", "sensor_formats": ["XYZITRR"]}


def test_a_newer_profile_format_is_a_version_error_before_any_field(tmp_path):
    pkg = future_package(tmp_path)
    with pytest.raises(ProfileError) as e:
        Layout(REPO, pkg, str(tmp_path / "ws"))
    assert str(e.value) == "%s: %s" % (os.path.join(pkg, PACKAGE_MANIFEST), NEWER)
    assert "unknown field" not in str(e.value)


def test_the_version_check_comes_before_the_profile_is_parsed(tmp_path, monkeypatch):
    """The robot.yaml is never opened: the version error comes first (not `obstacles.future_field: unknown field`)."""
    pkg = future_package(tmp_path)
    import profile_lib.schema as schema
    opened = []
    monkeypatch.setattr(schema, "_load", lambda *a, **k: opened.append(a[0]))
    with pytest.raises(ProfileError, match="requires robot_profile >=1.6,<2"):
        Layout(REPO, pkg, str(tmp_path / "ws"))
    assert opened == []


def test_render_cli_reports_the_version_error(tmp_path):
    pkg = future_package(tmp_path)
    p = subprocess.run([sys.executable, RENDER, "--robot", "pkgbot", "--site", "pkgsite", "--package", pkg,
                        "--workspace", str(tmp_path / "ws")], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                       universal_newlines=True)
    assert p.returncode == 2 and NEWER in p.stderr and "unknown field" not in p.stderr, p.stderr
    assert not os.path.exists(str(tmp_path / "ws" / "apps"))             # nothing rendered


def test_run_cli_reports_the_version_error(tmp_path):
    pkg = future_package(tmp_path)
    p = subprocess.run([sys.executable, RUN, "check", "--robot", "pkgbot", "--site", "pkgsite", "--level", "0",
                        "--package", pkg, "--workspace", str(tmp_path / "ws")], stdout=subprocess.PIPE,
                       stderr=subprocess.PIPE, universal_newlines=True)
    assert p.returncode == 2 and NEWER in p.stderr, p.stderr


def test_without_the_check_the_same_package_fails_on_the_field(tmp_path):
    """What a core before R1 does with it (it never reads requires): the profile's unknown field."""
    pkg = future_package(tmp_path)
    write_manifest(pkg, manifest(requires={"robot_profile": ">=1.0,<2"}))
    lay = Layout(REPO, pkg, str(tmp_path / "ws"))
    from render import load_profiles
    with pytest.raises(ProfileError, match="obstacles.future_field: unknown field"):
        load_profiles(lay, "pkgbot", "pkgsite")


@pytest.mark.parametrize("requires,words", [
    ({"robot_profile": ">=0.1,<1"}, ["requires robot_profile >=0.1,<1", "provides robot_profile 1.5",
                                     "Use an older Dora Nav or a newer package."]),
    ({"chassis_contract": ">=1.4,<2"}, ["requires chassis_contract >=1.4,<2", "provides chassis_contract 1.3"]),
    ({"robot_profile": ">=2.0,<3"}, ["provides robot_profile 1.5", "Use a newer Dora Nav"]),
    ({"module_description": ">=1.3,<2"}, ["requires module_description >=1.3,<2",
                                          "provides module_description 1.2"]),
    ({"robot_profile": ">=1.0,<2", "sensor_formats": ["XYZITRR", "AIRY2"]},
     ["requires sensor_formats AIRY2", "IMU_JSON, MID360, SOURCE_CLOUD, XYZI, XYZITRR"]),
    ({"robot_profile": ">=1.0,<2", "semantic_map": ">=1.0,<2"},
     ["requires an interface 'semantic_map' this Dora Nav does not provide"]),
    ({"dviz_protocol": ">=1.0,<2"}, ["not an interface a package can require"]),
    ({"robot_profile": "1.0"}, ["requires.robot_profile", "expected clauses"]),
    ({"sensor_formats": "XYZITRR"}, ["requires.sensor_formats: expected a list"]),
    ({}, ["requires: missing"]),
])
def test_bad_or_unmet_requires(tmp_path, requires, words):
    pkg = make_package(tmp_path)
    write_manifest(pkg, manifest(requires=requires))
    with pytest.raises(ProfileError) as e:
        Layout(REPO, pkg, str(tmp_path / "ws"))
    for w in words:
        assert w in str(e.value), str(e.value)


@pytest.mark.parametrize("mv,words", [
    (2, ["manifest format 2.0", "reads 1.0 to 1.1", "Use a newer Dora Nav"]),
    ("1.2", ["manifest format 1.2", "Use a newer Dora Nav"]),
    (0, ["manifest format 0.0", "Use an older Dora Nav"]),
    ("one", ["manifest_version", "MAJOR.MINOR"]),
])
def test_manifest_format_versions(tmp_path, mv, words):
    pkg = make_package(tmp_path)
    write_manifest(pkg, manifest(manifest_version=mv))
    with pytest.raises(ProfileError) as e:
        Layout(REPO, pkg, str(tmp_path / "ws"))
    for w in words:
        assert w in str(e.value), str(e.value)


@pytest.mark.parametrize("over,words", [
    ({"dora_nav": {"commit": "abc"}}, ["dora_nav: unknown field"]),
    ({"package": None}, ["package: expected the package's name"]),
    ({"verified": [{"core": {"repo": "r"}}]}, ["verified[0].core"]),
    ({"verified": [{"core": {"commit": "c"}, "by": "me"}]}, ["verified[0].by: unknown field"]),
    ({"provides": {"maps": []}}, ["provides"]),
])
def test_malformed_1_0_manifests(tmp_path, over, words):
    pkg = make_package(tmp_path)
    write_manifest(pkg, manifest(**over))
    with pytest.raises(ProfileError) as e:
        Layout(REPO, pkg, str(tmp_path / "ws"))
    for w in words:
        assert w in str(e.value), str(e.value)


# --- manifest format 1.1 (nav modules C4): depends, provides.modules, requires module_description / port_types ---

def _module_package(tmp_path):
    """make_package plus a module description of the package (modules/_catalog/pkg_loc.yaml)."""
    pkg = make_package(tmp_path)
    os.makedirs(os.path.join(pkg, "modules", "_catalog"))
    with open(os.path.join(pkg, "modules", "_catalog", "pkg_loc.yaml"), "w") as f:
        f.write("module: pkg_loc\n")
    return pkg


def test_the_1_1_manifest_is_read(tmp_path):
    pkg, dep = _module_package(tmp_path), make_package(tmp_path / "dep")
    write_manifest(dep, manifest(package="dep-pkg"))
    write_manifest(pkg, manifest(manifest_version="1.1", depends=[{"package": "dep-pkg", "commit": "abc"}],
                                 provides={"robots": ["pkgbot"], "modules": ["pkg_loc"]},
                                 requires={"robot_profile": ">=1.1,<2", "module_description": ">=1.0,<2",
                                           "port_types": ">=1.0,<2"}))
    lay = Layout(REPO, [pkg, dep], str(tmp_path / "ws"))
    m = lay.manifest
    assert m["manifest_version"] == "1.1" and m["provides"]["modules"] == ["pkg_loc"]
    assert m["requires"] == {"robot_profile": ">=1.1,<2", "module_description": ">=1.0,<2", "port_types": ">=1.0,<2"}
    assert [w for w in lay.warnings if "depends" in w or "dep-pkg" in w]      # the commit cannot be checked: a warning


@pytest.mark.parametrize("over,field", [
    ({"depends": [{"package": "dep-pkg"}]}, "depends"),
    ({"provides": {"robots": ["pkgbot"], "modules": ["pkg_loc"]}}, "provides.modules"),
])
def test_a_1_0_manifest_may_not_use_the_1_1_keys(tmp_path, over, field):
    # a manifest that says 1.0 is one a 1.0 Dora Nav reads: the keys format 1.1 added are refused with the format to
    # declare, so an older Dora Nav refuses the package by its format version, not by an unknown field
    pkg = _module_package(tmp_path)
    write_manifest(pkg, manifest(**over))
    with pytest.raises(ProfileError) as e:
        Layout(REPO, pkg, str(tmp_path / "ws"))
    assert "%s: %s: needs manifest format 1.1" % (os.path.join(pkg, PACKAGE_MANIFEST), field) in str(e.value)
    assert 'manifest_version: "1.1"' in str(e.value)


@pytest.mark.parametrize("depends,words", [
    ("dep-pkg", ["depends: expected a list of {package, commit}"]),
    ([{"package": "dep-pkg", "comit": "abc"}], ["depends[0].comit: unknown field"]),
    ([{"commit": "abc"}], ["depends[0].package: expected the name of a package"]),
])
def test_malformed_depends(tmp_path, depends, words):
    pkg = make_package(tmp_path)
    write_manifest(pkg, manifest(manifest_version="1.1", depends=depends))
    with pytest.raises(ProfileError) as e:
        Layout(REPO, pkg, str(tmp_path / "ws"))
    for w in words:
        assert w in str(e.value), str(e.value)


def test_the_old_manifest_still_refuses_depends(tmp_path):
    # the format before 1.0 stays as R1 reads it: depends is not one of its keys
    pkg = make_package(tmp_path)
    write_manifest(pkg, OLD + "depends: [{package: dep-pkg}]\n")
    with pytest.raises(ProfileError, match="depends: unknown field"):
        Layout(REPO, pkg, str(tmp_path / "ws"))


def test_a_range_without_an_upper_bound_warns(tmp_path):
    pkg = make_package(tmp_path)
    write_manifest(pkg, manifest(requires={"robot_profile": ">=1.0"}))
    lay = Layout(REPO, pkg, str(tmp_path / "ws"))
    assert len(lay.warnings) == 1 and "no upper bound" in lay.warnings[0] and ">=1.0,<2" in lay.warnings[0]


OLD = """package: agilex-hunter-dora-node
dora_nav:
  repo: https://github.com/bobdingAI/DORA_NAV-private
  branch: feature/hunter-se
  commit: 1df5cae50b7a96ff1eff299d63ac835d3f7bc96d
chassis_contract_version: 1
provides:
  robots: [pkgbot]
"""


def test_the_old_manifest_is_read_with_a_warning(tmp_path):
    pkg = make_package(tmp_path)
    write_manifest(pkg, OLD)
    lay = Layout(REPO, pkg, str(tmp_path / "ws"))
    m = lay.manifest
    assert m["manifest_version"] is None and m["package"] == "agilex-hunter-dora-node"
    assert m["verified"] == [{"core": {"repo": "https://github.com/bobdingAI/DORA_NAV-private",
                                       "branch": "feature/hunter-se",
                                       "commit": "1df5cae50b7a96ff1eff299d63ac835d3f7bc96d"}}]
    assert m["requires"] == {"chassis_contract": ">=1.0,<2"}
    assert len(lay.warnings) == 1 and "declares no compatibility range" in lay.warnings[0]


def test_old_manifest_render_works_and_warns(tmp_path):
    pkg = make_package(tmp_path)
    write_manifest(pkg, OLD)
    p = subprocess.run([sys.executable, RENDER, "--robot", "pkgbot", "--site", "pkgsite", "--package", pkg,
                        "--workspace", str(tmp_path / "ws")], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                       universal_newlines=True)
    assert p.returncode == 0, p.stderr
    assert "render.py: warning:" in p.stderr and "declares no compatibility range" in p.stderr


def test_the_old_manifest_warning_names_a_format_that_reads_it(tmp_path):
    # nav modules C4 review: the warning said "Move it to manifest format 1.0", and an old manifest with
    # provides.modules (the outside module packages) rewritten as 1.0 is refused ("provides.modules: needs manifest
    # format 1.1"). It names the core's current format; following it loads
    pkg = _module_package(tmp_path)
    write_manifest(pkg, OLD + "  modules: [pkg_loc]\n")
    lay = Layout(REPO, pkg, str(tmp_path / "ws"))
    assert lay.manifest["provides"]["modules"] == ["pkg_loc"]
    (warn,) = [w for w in lay.warnings if "no manifest_version" in w]
    named = re.search(r"Move it to manifest format (\d+\.\d+)", warn)
    assert named and named.group(1) == "1.1", warn
    write_manifest(pkg, manifest(manifest_version=named.group(1),
                                 provides={"robots": ["pkgbot"], "modules": ["pkg_loc"]},
                                 requires={"robot_profile": ">=1.1,<2", "module_description": ">=1.0,<2",
                                           "chassis_contract": ">=1.0,<2"}))
    lay = Layout(REPO, pkg, str(tmp_path / "ws"))
    assert lay.manifest["manifest_version"] == "1.1" and lay.manifest["provides"]["modules"] == ["pkg_loc"]
    assert lay.warnings == []


@pytest.mark.parametrize("text", ["package: x\ndora_nav: any\n", "name: xyzi_pkg\n", ""])
def test_minimal_old_manifests_still_mark_a_package(tmp_path, text):
    pkg = make_package(tmp_path)
    write_manifest(pkg, text)
    lay = Layout(REPO, pkg, str(tmp_path / "ws"))
    assert lay.manifest["verified"] == [] and lay.warnings


def test_old_manifest_with_an_unknown_chassis_major_is_refused(tmp_path):
    pkg = make_package(tmp_path)
    write_manifest(pkg, OLD.replace("chassis_contract_version: 1", "chassis_contract_version: 2"))
    with pytest.raises(ProfileError, match="requires chassis_contract >=2.0,<3; this Dora Nav provides "
                                           "chassis_contract 1.3"):
        Layout(REPO, pkg, str(tmp_path / "ws"))


def test_a_core_without_versions_refuses_a_package(tmp_path):
    pkg = make_package(tmp_path)
    with pytest.raises(ProfileError, match="before R1 has no interface versions"):
        read_manifest(pkg, str(tmp_path))


def test_the_manifest_keys_are_fingerprinted():
    assert layout_mod.MANIFEST_KEYS[""] == ("manifest_version", "package", "requires", "verified", "provides",
                                            "depends")
    assert layout_mod.MANIFEST_KEYS["provides"] == ("robots", "drivers", "sites", "modules")
    assert layout_mod.MANIFEST_KEYS["depends[]"] == ("package", "commit")


def test_report_records_versions_and_requires(tmp_path):
    pkg, ws = make_package(tmp_path), str(tmp_path / "ws")
    p = subprocess.run([sys.executable, RUN, "check", "--robot", "pkgbot", "--site", "pkgsite", "--level", "0",
                        "--package", pkg, "--workspace", ws], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                       universal_newlines=True)
    assert p.returncode == 0, p.stdout + p.stderr
    meta = json.load(open(os.path.join(ws, "conformance", "pkgbot", "report.json")))["meta"]
    assert meta["provenance"]["interfaces"]["robot_profile"] == "1.5"
    assert meta["provenance"]["interfaces"]["module_description"] == "1.2"
    assert meta["provenance"]["interfaces"]["chassis_contract"] == "1.3"
    assert meta["provenance"]["interfaces"]["sensor_formats.XYZITRR"] == "1.0"
    pp = meta["package_provenance"]
    assert pp["git_head"] is None                       # the test package is no git work tree
    assert pp["package"] == "test-pkg" and pp["manifest_version"] == "1.0" and pp["warnings"] == []
    assert pp["requires"]["robot_profile"] == ">=1.0,<2" and pp["requires"]["sensor_formats"] == ["XYZITRR"]
