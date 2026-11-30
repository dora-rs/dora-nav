import copy
import sys
import os

import pytest

from conflib import kit
from conflib.kit import KitError, load_double, load_kit, missing_events, missing_not_ready
from profile_lib.schema import load_driver

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
DRIVERS = os.path.join(REPO, "robots", "_drivers")


def make_repo(tmp_path, text, robot="r1"):
    d = tmp_path / "robots" / robot
    d.mkdir(parents=True)
    (d / "kit.yaml").write_text(text)
    return str(tmp_path)


GOOD = "kit_version: 1\nrobot: r1\nstack: lio3d\nclaims: 2\n"


def test_tracer_kit_loads():
    k = load_kit(REPO, "tracer_mini")
    assert k["claims"] == 4 and k["stack"] == "lio3d"              # L4 reached on the car 2026-11-25 (F3: 2 until then)
    assert k["live"]["max_goal_dist_m"] == 1.0 and k["exceptions"] == []
    line = [ln for ln in open(os.path.join(REPO, "robots", "tracer_mini", "kit.yaml")) if ln.startswith("claims:")]
    assert len(line) == 1 and "L4 reached on the car" in line[0]


def test_defaults(tmp_path):
    k = load_kit(make_repo(tmp_path, GOOD), "r1")
    assert k["live"] == {"max_goal_dist_m": 1.0} and k["exceptions"] == []


@pytest.mark.parametrize("text,field", [
    (GOOD + "extra: 1\n", "extra"),
    (GOOD + "claims: 3\n", "claims"),
    (GOOD.replace("kit_version: 1", "kit_version: 2"), "kit_version"),
    (GOOD.replace("robot: r1", "robot: other"), "robot"),
    (GOOD.replace("lio3d", "lidar2d"), "stack"),
    (GOOD.replace("claims: 2", "claims: 5"), "claims"),
    (GOOD.replace("claims: 2", "claims: 3"), "claims"),          # L3 is no level a kit can claim (F3)
    (GOOD.replace("claims: 2", "claims: -1"), "claims"),
    (GOOD.replace("claims: 2", "claims: 2.0"), "claims"),
    (GOOD + "live: {max_goal_dist_m: 0}\n", "live.max_goal_dist_m"),
    (GOOD + "live: {bogus: 1}\n", "live.bogus"),
    (GOOD + "exceptions: [{check: C7.x}]\n", "exceptions[0].reason"),
    (GOOD + "exceptions: [{check: C7.x, reason: r, zzz: 1}]\n", "exceptions[0].zzz"),
])
def test_kit_errors(tmp_path, text, field):
    with pytest.raises(KitError) as e:
        load_kit(make_repo(tmp_path, text), "r1")
    assert field in str(e.value) and "kit.yaml" in str(e.value)


@pytest.mark.parametrize("level", [0, 1, 2, 4])
def test_claims_levels(tmp_path, level):
    assert load_kit(make_repo(tmp_path, GOOD.replace("claims: 2", "claims: %d" % level)), "r1")["claims"] == level


def test_claims_3_names_the_allowed_levels(tmp_path):
    with pytest.raises(KitError) as e:
        load_kit(make_repo(tmp_path, GOOD.replace("claims: 2", "claims: 3")), "r1")
    assert "0, 1, 2 or 4" in str(e.value) and "L3" in str(e.value)


def test_missing_file(tmp_path):
    with pytest.raises(KitError):
        load_kit(str(tmp_path), "nope")


def test_exception_loads(tmp_path):
    k = load_kit(make_repo(tmp_path, GOOD + "exceptions:\n  - {check: C7.rc_override, reason: no rc, approved_by: bob}\n"), "r1")
    assert k["exceptions"] == [{"check": "C7.rc_override", "reason": "no rc", "approved_by": "bob", "date": None}]


ALLOWED = ["C7.rc_override", "C7.base_fault", "C10.not_ready"]
REFUSED = ["C4.timeout_zero", "static.double", "C7.base_silent", "C10.no_feedback", "C10.low_battery", "C1.boot_disarmed",
           "L4.estop", "S2.goal", "chassis.case", "kit.exception.C7.rc_override", "C7.rc_override.x", "C7"]


def test_exemptable_is_the_guides_list():               # docs/ROBOT_KIT.md "例外怎么提" (final review F2)
    assert kit.EXEMPTABLE == frozenset(ALLOWED)


@pytest.mark.parametrize("approved", ["bob", "null"])
@pytest.mark.parametrize("check", REFUSED)
def test_exception_outside_the_allow_list_is_refused(tmp_path, check, approved):
    text = GOOD + "exceptions:\n  - {check: %s, reason: r, approved_by: %s}\n" % (check, approved)
    with pytest.raises(KitError) as e:
        load_kit(make_repo(tmp_path, text), "r1")
    msg = str(e.value)
    assert "exceptions[0].check" in msg and repr(check) in msg and "C10.not_ready" in msg


@pytest.mark.parametrize("check", ALLOWED)
def test_exception_in_the_allow_list_loads(tmp_path, check):
    k = load_kit(make_repo(tmp_path, GOOD + "exceptions:\n  - {check: %s, reason: r, approved_by: bob}\n" % check),
                 "r1")
    assert [e["check"] for e in k["exceptions"]] == [check]


def test_duplicate_key(tmp_path):
    with pytest.raises(KitError) as e:
        load_kit(make_repo(tmp_path, GOOD + "claims: 1\n"), "r1")
    assert "duplicate" in str(e.value) and "claims" in str(e.value)


def tracer_driver():
    return load_driver("tracer_agilex", DRIVERS)


def test_tracer_double_loads():
    d = load_double(tracer_driver(), "tracer_agilex.yaml")
    assert set(d["events"]) == {"base_silent", "rc_override", "base_fault"}
    assert d["program"].endswith("fake_tracer_base.py")
    assert d["requires"] == ["vcan0"] and d["bind"]["params"] == {"port": "vcan0"}
    assert d["not_ready"] == ["no_feedback", "low_battery"]


def test_double_defaults():
    d = load_double({"kind": "chassis", "double": {"program": "x.py", "events": {"base_silent": "s"}}}, "f.yaml")
    assert d["args"] == [] and d["bind"]["params"] == {} and d["requires"] == [] and d["not_ready"] == []


def drv(**over):
    d = copy.deepcopy(tracer_driver())
    d["double"].update(over)
    return d


@pytest.mark.parametrize("over,field", [
    ({"events": {"base_silent": "x", "boom": "y"}}, "double.events.boom"),
    ({"requires": ["can0"]}, "double.requires"),
    ({"not_ready": ["bad"]}, "double.not_ready"),
    ({"program": 3}, "double.program"),
    ({"args": "x"}, "double.args"),
    ({"nope": 1}, "double.nope"),
    ({"events": {"base_silent": "lost", "rc_override": "lost", "base_fault": "fault"}}, "double.events"),
])
def test_double_errors(over, field):
    with pytest.raises(KitError) as e:
        load_double(drv(**over), "tracer_agilex.yaml")
    assert field in str(e.value) and "tracer_agilex.yaml" in str(e.value)


def test_double_missing_program():
    d = tracer_driver()
    del d["double"]["program"]
    with pytest.raises(KitError) as e:
        load_double(d, "f.yaml")
    assert "double.program" in str(e.value)


def test_chassis_without_double():
    d = tracer_driver()
    del d["double"]
    with pytest.raises(KitError) as e:
        load_double(d, "f.yaml")
    assert "double" in str(e.value)


def test_missing_events():
    only = {"events": {"base_silent": "s"}}
    assert missing_events(only, []) == ["base_fault", "rc_override"]
    ok = {"check": "C7.rc_override", "reason": "r", "approved_by": "bob"}
    assert missing_events(only, [ok]) == ["base_fault"]
    assert missing_events(only, [dict(ok, approved_by=None)]) == ["base_fault", "rc_override"]
    assert missing_events({"events": {"rc_override": "x", "base_fault": "y"}}, []) == ["base_silent"]
    assert missing_events({"events": {"rc_override": "x", "base_fault": "y"}},
                          [{"check": "C7.base_silent", "reason": "r", "approved_by": "b"}]) == ["base_silent"]


# --- final fix wave 2, G5 (M4): the guide's two "must"s on the double ------------------------------------------------

def test_double_event_reasons_must_be_distinct():
    """C7 tells the events apart by the reason the driver reports; two events with one reason prove nothing."""
    with pytest.raises(KitError) as e:
        load_double(drv(events={"base_silent": "base_silent", "rc_override": "stopped", "base_fault": "stopped"}),
                    "tracer_agilex.yaml")
    msg = str(e.value)
    assert "double.events" in msg and "'stopped'" in msg and "rc_override" in msg and "base_fault" in msg
    assert load_double(drv(events={"base_silent": "a", "rc_override": "b", "base_fault": "c"}), "f.yaml")


def test_missing_not_ready():
    ok = {"check": "C10.not_ready", "reason": "r", "approved_by": "bob"}
    assert missing_not_ready({"not_ready": ["no_feedback", "low_battery"]}, []) == []
    assert missing_not_ready({"not_ready": ["no_feedback"]}, []) == []
    assert missing_not_ready({"not_ready": ["low_battery"]}, []) == ["no_feedback"]
    assert missing_not_ready({"not_ready": []}, []) == ["no_feedback"]
    assert missing_not_ready({}, []) == ["no_feedback"]
    assert missing_not_ready({"not_ready": []}, [ok]) == []                       # an approved C10.not_ready waives it
    assert missing_not_ready({"not_ready": []}, [dict(ok, approved_by=None)]) == ["no_feedback"]
    assert missing_not_ready({"not_ready": []}, [dict(ok, check="C7.rc_override")]) == ["no_feedback"]


def test_missing_not_ready_exception_only_when_nothing_is_declared():
    """Pre-phase-2 P4: the approved C10.not_ready exception waives no_feedback only for a double that declares no
    not_ready state at all; once any state is declared, no_feedback must be among them, exception or not."""
    ok = {"check": "C10.not_ready", "reason": "r", "approved_by": "bob"}
    assert missing_not_ready({"not_ready": ["low_battery"]}, [ok]) == ["no_feedback"]
    assert missing_not_ready({"not_ready": ["low_battery"]}, []) == ["no_feedback"]
    assert missing_not_ready({"not_ready": []}, [ok]) == [] and missing_not_ready({}, [ok]) == []
    assert missing_not_ready({"not_ready": None}, [ok]) == []
    assert missing_not_ready({"not_ready": ["no_feedback", "low_battery"]}, [ok]) == []


# --- stack: lio3d or a localization module of the core / a package (nav modules P1b, Task 8) ---

def _loc_package(tmp_path):
    """A package providing the generic localization module test_loc (tools/profile/tests/test_sensors_pipeline.py)."""
    sys.path.insert(0, os.path.join(REPO, "tools", "profile", "tests"))
    from test_sensors_pipeline import make_pkg, FRONT
    layout = make_pkg(tmp_path / "pk", {"lidar2d": FRONT}, {"localization": "test_loc"})
    return layout


def _stack_kit(layout, stack):
    d = os.path.join(layout.package, "robots", "r1")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "kit.yaml"), "w") as f:
        f.write(GOOD.replace("lio3d", stack))
    with open(os.path.join(d, "robot.yaml"), "w") as f:
        f.write("robot: r1\n")


def test_stack_names_a_localization_module_of_a_package(tmp_path):
    layout = _loc_package(tmp_path)
    _stack_kit(layout, "test_loc")
    assert load_kit(layout, "r1")["stack"] == "test_loc"


def test_stack_of_the_core_localization_module_and_lio3d(tmp_path):
    layout = _loc_package(tmp_path)
    for stack in ("lio3d", "lio3d_hdl"):
        _stack_kit(layout, stack)
        assert load_kit(layout, "r1")["stack"] == stack


def test_stack_that_is_no_localization_module_lists_the_choices(tmp_path):
    layout = _loc_package(tmp_path)
    for bad in ("nope", "pure_pursuit"):          # unknown; a module of another role
        _stack_kit(layout, bad)
        with pytest.raises(KitError) as e:
            load_kit(layout, "r1")
        msg = str(e.value)
        assert "kit.yaml" in msg and "stack" in msg and "lio3d, lio3d_hdl, test_loc" in msg, msg


def test_stack_without_a_package_only_the_core_choices(tmp_path):
    with pytest.raises(KitError) as e:
        load_kit(make_repo(tmp_path, GOOD.replace("lio3d", "test_loc")), "r1")
    assert "lio3d" in str(e.value) and "test_loc" not in str(e.value).split("choose")[-1]
