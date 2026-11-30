"""chassis_contract_version in chassis driver descriptions (plan 4 step 1, third-party chassis v1 draft): not
declared = v1 (descriptions written before the field), an explicit 1, an unknown version or the field on another kind
of driver is an error; a chassis driver must output state, odom stays optional."""
import os
import shutil

import pytest
import yaml

from profile_lib.render_dataflow import (CHASSIS_CONTRACT_VERSIONS, chassis_contract_version, load_drivers,
                                         render_dataflow)
from profile_lib.schema import ProfileError, load_robot, load_site

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
CHASSIS = ("tracer_agilex", "go2_twist", "ref_ackermann", "hunter_v2")


def copy_repo(tmp_path):
    root = tmp_path / "repo"
    ignore = shutil.ignore_patterns("__pycache__", ".pytest_cache")
    for rel in ("robots", "sites", "contracts", os.path.join("tools", "profile"), os.path.join("modules", "_catalog"),
                "types"):
        shutil.copytree(os.path.join(REPO, rel), root / rel, ignore=ignore)
    for dirpath, dirnames, _ in os.walk(os.path.join(REPO, "modules")):
        if os.path.basename(dirpath) == "config":
            shutil.copytree(dirpath, root / os.path.relpath(dirpath, REPO))
            dirnames[:] = []
    return root


def edit_driver(root, name, edit):
    p = root / "robots" / "_drivers" / (name + ".yaml")
    d = yaml.safe_load(p.read_text())
    edit(d)
    p.write_text(yaml.safe_dump(d, sort_keys=False))


def tracer(root):
    return load_robot(str(root / "robots" / "tracer_mini" / "robot.yaml"))


def test_known_versions():
    assert CHASSIS_CONTRACT_VERSIONS == (1,)


@pytest.mark.parametrize("name", CHASSIS)
def test_every_chassis_driver_declares_v1(name):
    d = yaml.safe_load(open(os.path.join(REPO, "robots", "_drivers", name + ".yaml")))
    assert chassis_contract_version(d, name) == (1, True)


def test_not_declared_is_v1_and_renders_the_same(tmp_path):
    root = copy_repo(tmp_path)
    site = load_site(str(root / "sites" / "garage_20261121" / "site.yaml"))
    before = render_dataflow(tracer(root), site, str(root))
    edit_driver(root, "tracer_agilex", lambda d: d.pop("chassis_contract_version"))
    d, f = load_drivers(tracer(root), str(root))["chassis"]
    assert chassis_contract_version(d, f) == (1, False)
    assert render_dataflow(tracer(root), site, str(root)) == before          # the field never reaches the dataflow


@pytest.mark.parametrize("bad", [2, 0, "1", True, None, 1.5])
def test_an_unknown_version_is_refused(tmp_path, bad):
    root = copy_repo(tmp_path)
    edit_driver(root, "tracer_agilex", lambda d: d.update(chassis_contract_version=bad))
    with pytest.raises(ProfileError) as e:
        load_drivers(tracer(root), str(root))
    assert "tracer_agilex.yaml: chassis_contract_version" in str(e.value) and "known: 1" in str(e.value)


def test_only_chassis_drivers_have_a_version(tmp_path):
    root = copy_repo(tmp_path)
    edit_driver(root, "livox_mid360", lambda d: d.update(chassis_contract_version=1))
    with pytest.raises(ProfileError, match="only chassis drivers have one"):
        load_drivers(tracer(root), str(root))


def test_a_chassis_without_state_is_refused(tmp_path):
    root = copy_repo(tmp_path)
    edit_driver(root, "tracer_agilex", lambda d: d["node"].update(outputs=["odom"]))
    site = load_site(str(root / "sites" / "garage_20261121" / "site.yaml"))
    with pytest.raises(ProfileError, match=r"tracer_agilex\.yaml: node\.outputs: .*tracer/state"):
        render_dataflow(tracer(root), site, str(root))


def test_odom_is_optional(tmp_path):
    root = copy_repo(tmp_path)
    edit_driver(root, "tracer_agilex", lambda d: d["node"].update(outputs=["state"]))
    site = load_site(str(root / "sites" / "garage_20261121" / "site.yaml"))
    render_dataflow(tracer(root), site, str(root))                         # no node reads <chassis>/odom


def test_cmake_discovers_chassis_drivers():
    """W10 (plan 4 boundary report): the top CMakeLists.txt lists no chassis driver by hand; a new C++ driver under
    modules/chassis/<dir>/ is built without a core change."""
    text = open(os.path.join(REPO, "CMakeLists.txt")).read()
    assert "add_subdirectory(modules/chassis/${_dir})" in text
    code = [ln.split("#", 1)[0] for ln in text.splitlines()]
    assert not [ln for ln in code if "add_subdirectory(modules/chassis/" in ln and "${_dir}" not in ln]
