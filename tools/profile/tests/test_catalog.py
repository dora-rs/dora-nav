"""The core's nodes as module descriptions (modules/_catalog, modules/_catalog/spine)."""
import os

import pytest
import yaml

from profile_lib.layout import Layout
from profile_lib.modules import load_module
from profile_lib.render_dataflow import render_dataflow
from profile_lib.types import load_types
from render import load_profiles

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))

CATALOG = ["lio3d_hdl", "super_lio_map", "cloud_to_scan", "astar_planner", "hybrid_astar", "pure_pursuit",
           "navcmd", "goal_resume", "cmd_gate", "nav_logger"]


def load(name):
    return load_module(Layout(REPO), name, load_types([REPO]))


@pytest.mark.parametrize("name", CATALOG)
def test_catalog_description_loads(name):
    assert load(name)["module"] == name


def test_spine_is_fixed_and_core_only():
    for name in ("navcmd", "goal_resume", "cmd_gate", "nav_logger"):
        m = load(name)
        assert m["role"].startswith("spine.") and m["fixed"] is True


def test_template_node_ids_are_all_described():
    ids = {n["id"] for name in CATALOG for n in load(name)["nodes"]}
    tmpl = yaml.safe_load(render_dataflow(*load_profiles(REPO, "tracer_mini", "garage_20261121"), REPO))
    assert {n["id"] for n in tmpl["nodes"]} - {"livox", "tracer"} <= ids
