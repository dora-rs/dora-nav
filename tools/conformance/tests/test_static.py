import os
import shutil
import sys

import pytest
import yaml

from conflib.static_checks import _check_bridge_identity, run_static

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def by_id(results):
    return {r.id: r for r in results}


def make_repo(tmp_path):
    dst = tmp_path / "repo"
    dst.mkdir()
    for d in ("robots", "sites", "contracts", os.path.join("modules", "_catalog"), "types"):
        shutil.copytree(os.path.join(REPO, d), str(dst / d))
    shutil.copytree(os.path.join(REPO, "tools", "profile"), str(dst / "tools" / "profile"),
                    ignore=shutil.ignore_patterns("__pycache__"))
    for root, dirs, _ in os.walk(os.path.join(REPO, "modules")):
        if os.path.basename(root) == "config":
            rel = os.path.relpath(root, REPO)
            shutil.copytree(root, str(dst / rel))
            dirs[:] = []
    return str(dst)


def test_tracer_all_pass(tmp_path):
    rs = run_static(REPO, "tracer_mini", "garage_20261121", str(tmp_path / "w"))
    d = by_id(rs)
    assert all(r.level == 0 for r in rs)
    assert all(r.result == "PASS" for r in rs), [(r.id, r.evidence) for r in rs if r.result != "PASS"]
    for k in ("static.profile", "static.render", "static.configs", "static.drivers_implemented", "static.kit",
              "static.double", "static.model", "static.rpp_safety", "static.bridge_identity", "static.golden",
              "static.chassis_contract", "static.no_ros", "static.modules", "static.types",
              "static.safety_wiring", "static.map_bundle"):
        assert k in d
    assert "static.site_replay" not in d        # only a site with replay: has it (P4, Review Focus 5)


def test_repo_not_written(tmp_path):
    gen = os.path.join(REPO, "apps", "tracer", "gen")
    before = sorted(os.listdir(gen)) if os.path.isdir(gen) else None
    run_static(REPO, "tracer_mini", "garage_20261121", str(tmp_path / "w"))
    assert (sorted(os.listdir(gen)) if os.path.isdir(gen) else None) == before


def test_no_double_fails(tmp_path):
    repo = make_repo(tmp_path)
    p = os.path.join(repo, "robots", "_drivers", "tracer_agilex.yaml")
    d = yaml.safe_load(open(p))
    del d["double"]
    yaml.safe_dump(d, open(p, "w"))
    rs = by_id(run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    assert rs["static.double"].result == "FAIL"
    assert "static.golden" not in rs


def test_collision_off_fails(tmp_path):
    repo = make_repo(tmp_path)
    p = os.path.join(repo, "robots", "tracer_mini", "robot.yaml")
    t = open(p).read()
    assert "use_collision_detection: true" in t
    open(p, "w").write(t.replace("use_collision_detection: true", "use_collision_detection: false"))
    rs = by_id(run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    assert rs["static.rpp_safety"].result == "FAIL"


def test_big_model_fails(tmp_path):
    repo = make_repo(tmp_path)
    with open(os.path.join(repo, "robots", "tracer_mini", "model", "tracer_mini.stl"), "wb") as f:
        f.write(b"\0" * (5 * 1024 * 1024))
    rs = by_id(run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    assert rs["static.model"].result == "FAIL"


def test_broken_profile_does_not_raise(tmp_path):
    repo = make_repo(tmp_path)
    p = os.path.join(repo, "robots", "tracer_mini", "robot.yaml")
    open(p, "w").write("robot: TODO\n")
    rs = run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w"))
    assert rs[0].id == "static.profile" and rs[0].result == "FAIL" and "robot.yaml" in rs[0].evidence
    assert [r.id for r in rs] == ["static.profile"]


ROBOT = {"robot_id": "tracer", "base": {"footprint": [[0.09, 0.2], [0.09, -0.2], [-0.31, -0.2], [-0.31, 0.2]]}}
BRIDGE = {"robot_id": "tracer", "footprint": [[0.09, 0.2], [0.09, -0.2], [-0.31, -0.2], [-0.31, 0.2]]}


def test_bridge_identity():
    assert _check_bridge_identity(BRIDGE, ROBOT).result == "PASS"
    assert _check_bridge_identity(dict(BRIDGE, robot_id="x"), ROBOT).result == "FAIL"
    assert _check_bridge_identity(dict(BRIDGE, footprint=BRIDGE["footprint"][:3]), ROBOT).result == "FAIL"
    moved = [list(p) for p in BRIDGE["footprint"]]
    moved[0][0] = 0.1
    assert _check_bridge_identity(dict(BRIDGE, footprint=moved), ROBOT).result == "FAIL"


def test_run_static_refuses_work_under_apps():
    from conflib.report import EnvError
    gen = os.path.join(REPO, "apps", "tracer", "gen")
    before = sorted(os.listdir(gen)) if os.path.isdir(gen) else None
    for w in (os.path.join(REPO, "apps", "tracer"), os.path.join(REPO, "apps")):
        with pytest.raises(EnvError):
            run_static(REPO, "tracer_mini", "garage_20261121", w)
    assert (sorted(os.listdir(gen)) if os.path.isdir(gen) else None) == before


@pytest.mark.parametrize("check", ["C4.timeout_zero", "static.double", "C7.base_silent"])
def test_exception_outside_the_allow_list_fails_static_kit(tmp_path, check):     # final review F2
    repo = make_repo(tmp_path)
    p = os.path.join(repo, "robots", "tracer_mini", "kit.yaml")
    t = open(p).read()
    assert "exceptions: []" in t
    open(p, "w").write(t.replace("exceptions: []", "exceptions: [{check: %s, reason: r, approved_by: me}]" % check))
    rs = by_id(run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    assert rs["static.kit"].result == "FAIL" and check in rs["static.kit"].evidence


# --- final fix wave 2, G5 (M4): not_ready must declare no_feedback, unless C10.not_ready is approved -----------------

def _set_double(repo, **over):
    p = os.path.join(repo, "robots", "_drivers", "tracer_agilex.yaml")
    d = yaml.safe_load(open(p))
    d["double"].update(over)
    yaml.safe_dump(d, open(p, "w"))


def _set_exception(repo, entry):
    p = os.path.join(repo, "robots", "tracer_mini", "kit.yaml")
    t = open(p).read()
    open(p, "w").write(t.replace("exceptions: []", "exceptions: [%s]" % entry))


@pytest.mark.parametrize("not_ready", [["low_battery"], []])
def test_double_without_no_feedback_fails(tmp_path, not_ready):
    repo = make_repo(tmp_path)
    _set_double(repo, not_ready=not_ready)
    rs = by_id(run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    assert rs["static.double"].result == "FAIL" and "no_feedback" in rs["static.double"].evidence
    assert "C10.not_ready" in rs["static.double"].evidence


@pytest.mark.parametrize("approved, result", [("bob", "PASS"), ("null", "FAIL")])
def test_double_without_no_feedback_needs_an_approved_c10_not_ready(tmp_path, approved, result):
    repo = make_repo(tmp_path)
    _set_double(repo, not_ready=[])
    _set_exception(repo, "{check: C10.not_ready, reason: r, approved_by: %s}" % approved)
    rs = by_id(run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    assert rs["static.double"].result == result, rs["static.double"].evidence


def test_double_declaring_states_without_no_feedback_fails_despite_an_approved_exception(tmp_path):
    """Pre-phase-2 P4: the C10.not_ready exception counts only when not_ready is empty."""
    repo = make_repo(tmp_path)
    _set_double(repo, not_ready=["low_battery"])
    _set_exception(repo, "{check: C10.not_ready, reason: r, approved_by: bob}")
    rs = by_id(run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    r = rs["static.double"]
    assert r.result == "FAIL" and "no_feedback" in r.evidence and "declares nothing" in r.evidence, r.evidence


def test_double_with_one_reason_for_two_events_fails(tmp_path):
    repo = make_repo(tmp_path)
    _set_double(repo, events={"base_silent": "base_silent", "rc_override": "base_fault", "base_fault": "base_fault"})
    rs = by_id(run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    assert rs["static.double"].result == "FAIL" and "'base_fault'" in rs["static.double"].evidence


# --- final fix wave 2, G6 (M6): an OSError writing <work> is the environment's, not a FAIL ---------------------------

def test_work_gen_unwritable_is_env_error(tmp_path):
    from conflib.report import EnvError
    work = tmp_path / "w"
    work.mkdir()
    (work / "gen").write_text("a file where <work>/gen must be a directory")
    with pytest.raises(EnvError) as e:
        run_static(REPO, "tracer_mini", "garage_20261121", str(work))
    assert str(work / "gen") in str(e.value) and "cannot write" in str(e.value)


def test_work_disk_full_is_env_error(tmp_path, monkeypatch):
    import render
    from conflib.report import EnvError

    def full(tmp_dir, files):
        raise OSError(28, "No space left on device")
    monkeypatch.setattr(render, "write_outputs", full)
    with pytest.raises(EnvError, match="No space left on device"):
        run_static(REPO, "tracer_mini", "garage_20261121", str(tmp_path / "w"))


def test_any_other_exception_in_a_check_is_still_a_fail(tmp_path, monkeypatch):
    import render

    def broken(*a, **k):
        raise ValueError("render bug")
    monkeypatch.setattr(render, "write_outputs", broken)
    rs = by_id(run_static(REPO, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    assert rs["static.configs"].result == "FAIL" and "render bug" in rs["static.configs"].evidence


def test_cli_work_gen_unwritable_exit2(tmp_path):
    import subprocess
    import sys
    work = tmp_path / "w"
    work.mkdir()
    (work / "gen").write_text("x")
    p = subprocess.run([sys.executable, os.path.join(REPO, "tools", "conformance", "run.py"), "check", "--robot",
                        "tracer_mini", "--site", "garage_20261121", "--level", "0", "--work", str(work)],
                       stdout=subprocess.PIPE, stderr=subprocess.PIPE, universal_newlines=True)
    assert p.returncode == 2 and "cannot write" in p.stderr and "Traceback" not in p.stderr
    assert len(p.stderr.strip().splitlines()) == 1 and not (work / "report.json").exists()


# --- pre-phase-2 P8: static.golden only for a robot that has tests/golden/<robot>/ ------------------------------------

def test_golden_only_for_a_robot_with_a_golden_directory(tmp_path, monkeypatch):
    """A robot without tests/golden/<robot>/ (here a twin of the Tracer, next to the Tracer's golden directory) gets no
    static.golden at all, and the Tracer golden tests never run for it; the Tracer itself still gets it."""
    import conflib.static_checks as sc
    repo = make_repo(tmp_path)
    shutil.copytree(os.path.join(REPO, "tests", "golden", "tracer_mini"),
                    os.path.join(repo, "tests", "golden", "tracer_mini"))
    twin = os.path.join(repo, "robots", "twin_mini")
    shutil.copytree(os.path.join(repo, "robots", "tracer_mini"), twin)
    for name in ("robot.yaml", "kit.yaml"):
        p = os.path.join(twin, name)
        t = open(p).read()
        assert "robot: tracer_mini" in t
        open(p, "w").write(t.replace("robot: tracer_mini", "robot: twin_mini", 1))
    ran = []
    monkeypatch.setattr(sc, "_check_golden", lambda repo_, robot: ran.append(robot) or
                        sc._r("static.golden", "PASS", "stub"))
    rs = run_static(repo, "twin_mini", "garage_20261121", str(tmp_path / "w_twin"))
    d = by_id(rs)
    assert d["static.profile"].result == "PASS", d["static.profile"].evidence      # the twin is a full, loadable kit
    assert "static.golden" not in d and ran == []
    assert [r.id for r in rs if r.result != "PASS"] == []
    d = by_id(run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w_tracer")))
    assert d["static.golden"].result == "PASS" and ran == ["tracer_mini"]


def test_golden_absent_for_the_go2_draft(tmp_path, monkeypatch):
    import conflib.static_checks as sc
    assert not os.path.isdir(os.path.join(REPO, "tests", "golden", "go2_mid360"))
    ran = []
    monkeypatch.setattr(sc, "_check_golden", lambda repo_, robot: ran.append(robot))
    rs = run_static(REPO, "go2_mid360", "garage_20261121", str(tmp_path / "w"))
    assert "static.golden" not in by_id(rs) and ran == []


def test_check_golden_runs_the_robots_own_tests(monkeypatch):
    """_check_golden(repo, robot) runs the tests registered for that robot, never the Tracer's in its place."""
    import conflib.static_checks as sc
    calls = []

    class P:
        returncode, stdout = 0, "2 passed\n"
    monkeypatch.setattr(sc.subprocess, "run", lambda argv, **kw: calls.append(argv) or P())
    monkeypatch.setattr(sc, "GOLDEN_TESTS", {"tracer_mini": ("t_tracer.py",), "go2": ("t_go2.py",)})
    assert sc._check_golden(REPO, "go2").result == "PASS" and calls[-1][-1:] == ["t_go2.py"]
    assert sc._check_golden(REPO, "tracer_mini").result == "PASS" and calls[-1][-1:] == ["t_tracer.py"]
    n = len(calls)
    r = sc._check_golden(REPO, "twin_mini")
    assert r.result == "FAIL" and "no golden test is registered for twin_mini" in r.evidence and len(calls) == n


def test_chassis_contract_declared_v1(tmp_path):
    rs = by_id(run_static(REPO, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    r = rs["static.chassis_contract"]
    assert r.result == "PASS" and "tracer_agilex v1 (declared)" in r.evidence and "odom" in r.evidence


def test_chassis_contract_not_declared_passes_as_v1(tmp_path):
    repo = make_repo(tmp_path)
    p = os.path.join(repo, "robots", "_drivers", "tracer_agilex.yaml")
    d = yaml.safe_load(open(p))
    del d["chassis_contract_version"]
    yaml.safe_dump(d, open(p, "w"))
    r = by_id(run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w")))["static.chassis_contract"]
    assert r.result == "PASS" and "not declared, read as 1" in r.evidence


def test_chassis_contract_unknown_version_fails_l0(tmp_path):
    repo = make_repo(tmp_path)
    p = os.path.join(repo, "robots", "_drivers", "tracer_agilex.yaml")
    d = yaml.safe_load(open(p))
    d["chassis_contract_version"] = 2
    yaml.safe_dump(d, open(p, "w"))
    rs = run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w"))
    assert [(r.id, r.result) for r in rs] == [("static.profile", "FAIL")]
    assert "chassis_contract_version: 2 is not a known version" in rs[0].evidence


def test_chassis_contract_without_state_fails(tmp_path):
    repo = make_repo(tmp_path)
    p = os.path.join(repo, "robots", "_drivers", "tracer_agilex.yaml")
    d = yaml.safe_load(open(p))
    d["node"]["outputs"] = ["odom"]
    yaml.safe_dump(d, open(p, "w"))
    rs = by_id(run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    assert rs["static.chassis_contract"].result == "FAIL" and "has no state" in rs["static.chassis_contract"].evidence
    assert rs["static.render"].result == "FAIL"


def test_hunter_chassis_contract_no_odom(tmp_path):
    r = by_id(run_static(REPO, "hunter_se", "area_3p2x4p6_20261127", str(tmp_path / "w")))["static.chassis_contract"]
    assert r.result == "PASS" and "hunter_v2 v1 (declared); outputs state (no odom: optional)" in r.evidence


# --- nav modules P1b, Task 8: static.modules / types / safety_wiring / map_bundle ---

NEW = ("static.modules", "static.types", "static.safety_wiring", "static.map_bundle")


def test_new_checks_follow_no_ros_in_order(tmp_path):
    rs = run_static(REPO, "tracer_mini", "garage_20261121", str(tmp_path / "w"))
    ids = [r.id for r in rs]
    i = ids.index("static.no_ros")
    assert ids[i + 1:i + 5] == list(NEW)


def test_new_checks_evidence_on_the_tracer(tmp_path):
    d = by_id(run_static(REPO, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    assert all(d[k].result == "PASS" for k in NEW), [(k, d[k].evidence) for k in NEW]
    assert "lio3d_hdl" in d["static.modules"].evidence and "localization 1" in d["static.modules"].evidence
    assert "checked" in d["static.types"].evidence and "port inputs" in d["static.types"].evidence
    ev = d["static.safety_wiring"].evidence
    assert ev == "nav: check_safety passed; localization: no chassis node; mapping: no chassis node", ev
    assert d["static.map_bundle"].evidence == "没有地图包"


def test_all_new_checks_pass_on_the_ackermann_reference(tmp_path):
    d = by_id(run_static(REPO, "ref_ackermann", "sim_box_3p2x4p6", str(tmp_path / "w")))
    assert all(d[k].result == "PASS" for k in NEW), [(k, d[k].evidence) for k in NEW]


def test_modules_fails_on_an_unsupported_contract_version(tmp_path):
    repo = make_repo(tmp_path)
    p = os.path.join(repo, "modules", "_catalog", "lio3d_hdl.yaml")
    t = open(p).read()
    assert "localization: 1" in t
    open(p, "w").write(t.replace("localization: 1", "localization: 9"))
    d = by_id(run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    assert d["static.modules"].result == "FAIL" and "contract.localization" in d["static.modules"].evidence
    assert d["static.types"].result == "FAIL"        # no module to wire: the same description error, not a crash


def test_modules_fails_on_an_unbound_slot(tmp_path):
    sys.path.insert(0, os.path.join(REPO, "tools", "profile", "tests"))
    from test_sensors_pipeline import make_pkg
    layout = make_pkg(tmp_path / "pk", {}, {"localization": "test_loc"})      # test_loc needs a lidar2d
    d = by_id(run_static(layout, "twod_bot", "garage_20261121", str(tmp_path / "w")))
    assert d["static.modules"].result == "FAIL" and "lidar2d" in d["static.modules"].evidence


def test_types_fails_on_a_port_type_mismatch(tmp_path):
    repo = make_repo(tmp_path)
    p = os.path.join(repo, "modules", "_catalog", "pure_pursuit.yaml")
    t = open(p).read()
    assert "accepts: [pose.map_base/v1]" in t
    open(p, "w").write(t.replace("accepts: [pose.map_base/v1]", "accepts: [loc.state/v1]"))
    d = by_id(run_static(repo, "tracer_mini", "garage_20261121", str(tmp_path / "w")))
    assert d["static.types"].result == "FAIL" and "localization.pose" in d["static.types"].evidence
    assert d["static.modules"].result == "PASS"


def _odom_layout(tmp_path):
    """A package robot whose localization module reads chassis.odom: its localization and mapping flows carry the
    chassis, listen-only (tools/profile/tests/test_flow_roles.py)."""
    sys.path.insert(0, os.path.join(REPO, "tools", "profile", "tests"))
    from test_flow_roles import odom_pkg
    return odom_pkg(tmp_path)


def test_safety_wiring_proves_the_listening_chassis(tmp_path):
    d = by_id(run_static(_odom_layout(tmp_path / "pk"), "twod_bot", "garage_20261121", str(tmp_path / "w")))
    r = d["static.safety_wiring"]
    assert r.result == "PASS", r.evidence
    assert "localization: chassis tracer listen-only (timer inputs tick; no cmd_vel / arm / estop source)" in r.evidence
    assert "mapping: chassis tracer listen-only" in r.evidence and r.evidence.startswith("nav: check_safety passed")


def test_safety_wiring_fails_on_an_armed_chassis_input(tmp_path):
    layout = _odom_layout(tmp_path / "pk")
    p = os.path.join(layout.package, "robots", "_drivers", "tracer_v2odom.yaml")
    t = open(p).read()
    assert "    arm: navcmd/arm\n" in t
    open(p, "w").write(t.replace("    arm: navcmd/arm\n", "    arm: dora/timer/millis/100\n"))    # a timer "arms" it
    d = by_id(run_static(layout, "twod_bot", "garage_20261121", str(tmp_path / "w")))
    ev = d["static.safety_wiring"].evidence
    assert d["static.safety_wiring"].result == "FAIL" and "arm" in ev
    assert "mapping: " in ev and "localization: " in ev       # the listening flows are named, not only nav


def test_safety_wiring_fails_when_the_listening_chassis_is_not_stripped(tmp_path, monkeypatch):
    import profile_lib.assemble as asm
    monkeypatch.setattr(asm, "listen_only", lambda block: block)
    d = by_id(run_static(_odom_layout(tmp_path / "pk"), "twod_bot", "garage_20261121", str(tmp_path / "w")))
    r = d["static.safety_wiring"]
    assert r.result == "FAIL" and "mapping:" in r.evidence and "localization:" in r.evidence, r.evidence
    assert "cmd_vel" in r.evidence


def test_map_bundle_pass_and_fail(tmp_path):
    sys.path.insert(0, os.path.join(REPO, "tools", "profile", "tests"))
    from test_bundles import RTYPE, bundle_pkg
    layout, vdir = bundle_pkg(tmp_path / "ok")
    d = by_id(run_static(layout, "twod_bot", "box", str(tmp_path / "w")))
    r = d["static.map_bundle"]
    assert r.result == "PASS" and RTYPE in r.evidence and os.path.basename(vdir) in r.evidence, r.evidence
    layout, vdir = bundle_pkg(tmp_path / "bad")
    path = os.path.join(vdir, "map.yaml")
    data = open(path, "rb").read()
    open(path, "wb").write(bytes([data[0] ^ 1]) + data[1:])      # same size, the manifest's sha256 no longer matches
    d = by_id(run_static(layout, "twod_bot", "box", str(tmp_path / "w2")))
    r = d["static.map_bundle"]
    assert r.result == "FAIL" and "map.yaml" in r.evidence and "sha256" in r.evidence, r.evidence


# nav modules P4: static.site_replay, only on a site with replay:
def _site_with_replay(tmp_path, replay):
    from profile_lib.layout import Layout
    pkg = tmp_path / "pkg"
    shutil.copytree(os.path.join(os.path.dirname(__file__), "fixtures", "loc_noisy_pkg"), str(pkg))
    (pkg / "sites" / "garage_replay").mkdir(parents=True)
    with open(os.path.join(REPO, "sites", "garage_20261121", "site.yaml")) as f:
        text = f.read().replace("site: garage_20261121", "site: garage_replay")
    (pkg / "sites" / "garage_replay" / "site.yaml").write_text(text + "replay: %s\n" % replay)
    return Layout(REPO, [str(pkg)], str(tmp_path / "ws"))


def test_site_replay_for_the_chosen_module_passes(tmp_path):
    rs = by_id(run_static(_site_with_replay(tmp_path, "{test_loc_noisy: /abs/tour.navrec}"), "twod_noisy",
                          "garage_replay", str(tmp_path / "w")))
    assert rs["static.site_replay"].result == "PASS", rs["static.site_replay"].evidence
    assert "test_loc_noisy -> /abs/tour.navrec" in rs["static.site_replay"].evidence


def test_site_replay_for_a_module_without_replay_fails(tmp_path):    # Review Focus 4
    rs = by_id(run_static(_site_with_replay(tmp_path, "{lio3d_hdl: /abs/tour.navrec}"), "tracer_mini",
                          "garage_replay", str(tmp_path / "w")))
    r = rs["static.site_replay"]
    assert r.result == "FAIL" and "lio3d_hdl" in r.evidence and "no replay:" in r.evidence, r.evidence


def test_site_replay_for_another_module_passes(tmp_path):    # Review Focus 4
    rs = by_id(run_static(_site_with_replay(tmp_path, "{some_other_module: /abs/x.navrec}"), "twod_noisy",
                          "garage_replay", str(tmp_path / "w")))
    r = rs["static.site_replay"]
    assert r.result == "PASS" and "no entry for test_loc_noisy" in r.evidence and "some_other_module" in r.evidence, \
        r.evidence


def test_site_replay_marks_an_entry_that_names_no_module_here(tmp_path):    # final review 2: a typo is visible
    rs = by_id(run_static(_site_with_replay(tmp_path, "{test_loc_noisey: /abs/x.navrec, lio3d_hdl: /abs/y.navrec}"),
                          "twod_noisy", "garage_replay", str(tmp_path / "w")))
    r = rs["static.site_replay"]
    assert r.result == "PASS" and "test_loc_noisey (no such module here)" in r.evidence, r.evidence
    assert "lio3d_hdl (no such module here)" not in r.evidence and "lio3d_hdl" in r.evidence, r.evidence
