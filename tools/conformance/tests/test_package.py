"""The conformance tool on a robot package outside the tree (plan docs/superpowers/plans/2026-11-29-robot-package-plan.md):
L0 from the package, the report and work in the workspace, the case's paths relative to the package, the live log
directory from the package's robot. L1 / L2 on a real package run on the hardware host (needs vcan0 and dora)."""
import importlib.util
import json
import os
import subprocess
import sys

import pytest

import run as runmod
from conflib import live
from conflib.chassis_suite import case_from_profile
from conflib.kit import load_kit
from conflib.static_checks import run_static, todo_paths
from profile_lib.layout import Layout

REPO = runmod.REPO
RUN = os.path.join(REPO, "tools", "conformance", "run.py")
_spec = importlib.util.spec_from_file_location("profile_test_layout",
                                               os.path.join(REPO, "tools", "profile", "tests", "test_layout.py"))
_tl = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_tl)
make_package = _tl.make_package


def test_l0_on_a_package_robot(tmp_path):
    pkg, ws = make_package(tmp_path), str(tmp_path / "ws")
    layout = Layout(REPO, pkg, ws)
    rs = {r.id: r for r in run_static(layout, "pkgbot", "pkgsite", os.path.join(ws, "conformance", "pkgbot"))}
    for k in ("static.profile", "static.render", "static.configs", "static.drivers_implemented",
              "static.chassis_contract", "static.kit", "static.double", "static.rpp_safety", "static.bridge_identity"):
        assert rs[k].result == "PASS", (k, rs[k].evidence)
    assert "static.golden" not in rs                         # golden files are the tree's own robots'
    assert rs["static.chassis_contract"].evidence.startswith("pkg_base v1")
    assert load_kit(layout, "pkgbot")["claims"] == 2 and todo_paths(layout, "pkgbot") == []


def test_cli_check_level0_writes_into_the_workspace(tmp_path):
    pkg, ws = make_package(tmp_path), str(tmp_path / "ws")
    p = subprocess.run([sys.executable, RUN, "check", "--robot", "pkgbot", "--site", "pkgsite", "--level", "0",
                        "--package", pkg, "--workspace", ws], stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                       universal_newlines=True)
    assert p.returncode == 0, p.stdout + p.stderr
    report = json.load(open(os.path.join(ws, "conformance", "pkgbot", "report.json")))
    meta = report["meta"]
    assert meta["package"] == pkg and meta["workspace"] == ws and meta["repo"] == REPO
    prov = meta["packages_provenance"]                       # one entry per package; no git head: not a work tree
    assert [(p["package"], p["path"], p["git_head"]) for p in prov] == [("test-pkg", pkg, None)]


def test_cli_check_package_needs_a_workspace(tmp_path):
    pkg = make_package(tmp_path)
    p = subprocess.run([sys.executable, RUN, "check", "--robot", "pkgbot", "--site", "pkgsite", "--level", "0",
                        "--package", pkg], stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    assert p.returncode == 2 and "needs --workspace" in p.stderr


def test_chassis_case_paths_are_relative_to_the_package(tmp_path):
    pkg, ws = make_package(tmp_path), str(tmp_path / "ws")
    case = case_from_profile(Layout(REPO, pkg, ws), "pkgbot", "pkgsite", str(tmp_path / "w"))
    assert case.node_block["path"] == os.path.join(pkg, "pkgbot_node", "chassis_node.py")
    assert case.double["program"] == os.path.join(pkg, "double", "fake_base.py")
    assert case.chassis_cfg["stop_hold_s"] == 0.4 and case.chassis_cfg["port"] == "vcan0"   # package default, bound
    assert case.restart.get("restart_policy") == "on-failure"


def test_live_log_root_from_the_package_robot(tmp_path, monkeypatch):
    monkeypatch.delenv("NAV_LOG_DIR", raising=False)
    pkg = make_package(tmp_path)
    assert live.log_root(Layout(REPO, pkg, str(tmp_path / "ws")), "pkgbot") == \
        os.path.expanduser("~/nvme/pkgbot_nav/dora_logs")
