"""The package's Dora Nav files agree with each other (scaffolded by Dora Nav tools/conformance/new_kit.py): the
manifest names what is here, the driver description's paths exist. Dora Nav's own checks (render, conformance L0) are
run from a Dora Nav checkout: docs/INTEGRATION.md section 9."""
import os

import yaml

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def load(*rel):
    with open(os.path.join(ROOT, *rel)) as f:
        return yaml.safe_load(f)


def test_manifest_names_what_is_here():
    m = load("dora_nav_package.yaml")
    assert str(m["manifest_version"]).split(".")[0] == "1" and m["package"]      # manifest format 1.x
    assert set(m["requires"]) >= {"robot_profile", "driver_description", "chassis_contract", "sensor_formats"}
    for robot in m["provides"].get("robots", []):
        assert load("robots", robot, "robot.yaml")["robot"] == robot
        assert load("robots", robot, "kit.yaml")["robot"] == robot
    for driver in m["provides"].get("drivers", []):
        assert load("robots", "_drivers", driver + ".yaml")["name"] == driver
    for site in m["provides"].get("sites", []):
        assert load("sites", site, "site.yaml")["site"] == site


def test_driver_paths_are_relative_to_the_package():
    for driver in load("dora_nav_package.yaml")["provides"].get("drivers", []):
        d = load("robots", "_drivers", driver + ".yaml")
        assert os.path.isfile(os.path.join(ROOT, d["double"]["program"]))
        if d.get("config"):
            assert os.path.isfile(os.path.join(ROOT, d["config"]["default"]))
        path = d["node"]["path"]
        assert not os.path.isabs(path) and not path.startswith("..")
