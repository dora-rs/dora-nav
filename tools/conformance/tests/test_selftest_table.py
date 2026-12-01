"""Selftest table and verdicts (conflib/selftest.py) without Dora: run_case, run_sim and the driver's log are faked.
The real runs (`run.py selftest`) are the controller's (task 8 step 5)."""
import json
import os

import pytest

from conflib import chassis_suite as cs
from conflib import selftest as st
from conflib.report import CheckResult, EnvError

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
DRIVER = os.path.join(REPO, "tools", "conformance", "selftest", "minimal_tracer_driver.py")
ACK_DRIVER = os.path.join(REPO, "tools", "conformance", "selftest", "minimal_ackermann_driver.py")
ALL_GROUPS = ["C%d" % n for n in range(1, 12)]


def r(cid, result="PASS", level=1):
    return CheckResult(cid, level, "clause", result, {})


def all_pass():
    """One PASS per check id a full L1 run of the Tracer produces."""
    ids = ["C1.boot_disarmed", "C2.state_rate", "C2.rc_flag", "C10.no_feedback", "C10.low_battery", "C3.cmd_match",
           "C3.cmd_capped", "C3.cmd_capped_neg", "C4.timeout_zero", "C5.disarm_stop", "C11.after_disarm", "C6.estop_stop",
           "C6.estop_blocks_arm", "C11.after_estop", "C6.rearm", "C7.base_silent", "C11.after_base_silent",
           "C7.rc_override", "C11.after_rc_override", "C7.base_fault", "C11.after_base_fault", "C8.upstream_lost",
           "C9.stop_zero", "C1.restart_disarmed", "C2.odom_format", "C6.estop_malformed_empty",
           "C6.estop_malformed_not_json", "C6.estop_malformed_no_key", "C6.estop_malformed_not_bool"]
    return [r(i) for i in ids]


def with_result(results, cid, result):
    return [CheckResult(x.id, x.level, x.clause, result if x.id == cid else x.result, x.evidence) for x in results]


# --- the table ------------------------------------------------------------------------------------------------------

def test_selftest_table_is_the_plans():
    assert st.SELFTEST == {"good": set(), "B1": {"C1"}, "B2": {"C4"}, "B3": {"C5"}, "B4": {"C6"}, "B5": {"C8"},
                           "B6": {"C2"}, "B7": {"C9"}, "B8": {"C3"}, "B9": {"C7"}, "B10": {"C10"}, "B11": {"C11"},
                           "B12": {"C3"}, "B16": {"C1"}, "B17": {"C6"}, "B18": {"C2"}, "B19": {"C2"},
                           "tracer_timeout_5s": {"C4"},
                           "good_ackermann": set(), "B13": {"C3"}, "B14": {"C3"}, "B15": {"C3"}}


def test_every_bad_driver_targets_one_group_of_c1_to_c11():
    bads = [k for k in st.SELFTEST if k.startswith("B")]
    assert sorted(bads, key=lambda k: int(k[1:])) == ["B%d" % n for n in range(1, 20)]
    for k in bads:
        assert len(st.SELFTEST[k]) == 1, k
        (g,) = st.SELFTEST[k]
        assert g in {"C%d" % n for n in range(1, 12)}, (k, g)
    assert {next(iter(st.SELFTEST[k])) for k in bads} == {"C%d" % n for n in range(1, 12)}   # every rule C1-C11
    # C3: no cap; reverse driven forward; Ackermann: no steer cap, no reverse cap, turning without moving
    assert [k for k in bads if st.SELFTEST[k] == {"C3"}] == ["B8", "B12", "B13", "B14", "B15"]


def test_order_is_guard_good_bad_timeout_ackermann_sim():
    assert st.ORDER == ("guard", "guard_double_args", "good", "B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8",
                        "B9", "B10", "B11", "B12", "B16", "B17", "B18", "B19", "tracer_timeout_5s", "good_ackermann",
                        "B13", "B14", "B15", "sim_robot_id")
    assert set(st.L1_CASES) == set(st.SELFTEST)


def _load(path, name):
    import importlib.util
    spec = importlib.util.spec_from_file_location(name, path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_the_driver_exists_and_shares_the_log_name():
    assert st.DRIVER_PATH == DRIVER and os.path.isfile(DRIVER)
    m = _load(DRIVER, "minimal_tracer_driver_t")
    assert m.LOG_NAME == st.DRIVER_LOG and m.BADS == tuple("B%d" % n for n in list(range(1, 13)) + [16, 17, 18, 19])
    assert st.ACK_DRIVER_PATH == ACK_DRIVER and os.path.isfile(ACK_DRIVER)
    a = _load(ACK_DRIVER, "minimal_ackermann_driver_t")
    assert a.LOG_NAME == st.DRIVER_LOG and a.BADS == ("B13", "B14", "B15")


def test_selftest_table_25():
    """25 cases; B13-B15 target C3; good_ackermann, B13-B15 run robots/ref_ackermann with the Ackermann reference
    driver; the Tracer's 21 (B16-B18 added 2026-11-28, B19 2026-11-29)."""
    assert len(st.ORDER) == 25 and len(set(st.ORDER)) == 25
    assert {k: st.SELFTEST[k] for k in ("B13", "B14", "B15")} == {"B13": {"C3"}, "B14": {"C3"}, "B15": {"C3"}}
    assert st.ACK_CASES == ("good_ackermann", "B13", "B14", "B15")
    for name in st.L1_CASES:
        want = (st.ACK_ROBOT, ACK_DRIVER) if name in st.ACK_CASES else (st.ROBOT, DRIVER)
        assert st.case_kit(name) == want, name
    assert st.ACK_ROBOT == "ref_ackermann" and st.ROBOT == "tracer_mini"
    tracer = ["guard", "guard_double_args", "good"] + ["B%d" % n for n in list(range(1, 13)) + [16, 17, 18, 19]] + \
        ["tracer_timeout_5s"]
    assert [n for n in st.ORDER if n not in st.ACK_CASES] == tracer + ["sim_robot_id"]
    with pytest.raises(ValueError):
        st.case_kit("guard")


# --- verdicts -------------------------------------------------------------------------------------------------------

def test_good_with_one_fail_is_fail():
    v = st.selftest_verdict("good", with_result(all_pass(), "C5.disarm_stop", "FAIL"))
    assert v.id == "selftest.good" and v.level == 0 and v.result == "FAIL"
    assert "C5.disarm_stop" in json.dumps(v.evidence)


def test_good_all_pass_is_pass():
    v = st.selftest_verdict("good", all_pass())
    assert v.result == "PASS" and v.level == 0


def test_good_with_a_skip_is_fail():                         # the good driver declares every event (R28)
    v = st.selftest_verdict("good", with_result(all_pass(), "C7.base_fault", "SKIP"))
    assert v.result == "FAIL" and "C7.base_fault" in json.dumps(v.evidence)


def test_good_without_some_group_is_fail():
    v = st.selftest_verdict("good", [x for x in all_pass() if not x.id.startswith("C9.")])
    assert v.result == "FAIL" and "C9" in v.evidence["missing_groups"]


def test_good_with_a_setup_fail_is_fail():
    v = st.selftest_verdict("good", [CheckResult("chassis.case", 1, "L1 setup", "FAIL", "no state output")])
    assert v.result == "FAIL"


def test_b2_with_c4_all_pass_is_fail():
    v = st.selftest_verdict("B2", with_result(all_pass(), "C5.disarm_stop", "FAIL"))
    assert v.id == "selftest.B2" and v.result == "FAIL"
    assert v.evidence["target"] == ["C4"] and v.evidence["caught_by"] == []
    assert v.evidence["failing"] == ["C5.disarm_stop"]


def test_b2_with_a_c4_fail_is_pass():
    v = st.selftest_verdict("B2", with_result(all_pass(), "C4.timeout_zero", "FAIL"))
    assert v.result == "PASS" and v.evidence["caught_by"] == ["C4.timeout_zero"]


def test_other_groups_failing_too_do_not_matter():
    rs = with_result(with_result(all_pass(), "C4.timeout_zero", "FAIL"), "C9.stop_zero", "FAIL")
    v = st.selftest_verdict("B2", rs)
    assert v.result == "PASS" and v.evidence["failing"] == ["C4.timeout_zero", "C9.stop_zero"]


@pytest.mark.parametrize("case, cid", [("B9", "C7.rc_override"), ("B10", "C10.no_feedback"),
                                       ("B11", "C11.after_estop"), ("B12", "C3.cmd_capped_neg")])
def test_b9_to_b12_are_caught_by_their_check(case, cid):                # final review F6; B12: pre-phase-2 P1
    assert st.selftest_verdict(case, all_pass()).result == "FAIL"
    v = st.selftest_verdict(case, with_result(all_pass(), cid, "FAIL"))
    assert v.result == "PASS" and v.evidence["caught_by"] == [cid]


def test_c1_does_not_match_c10_or_c11():
    rs = with_result(with_result(all_pass(), "C10.no_feedback", "FAIL"), "C11.after_disarm", "FAIL")
    v = st.selftest_verdict("B1", rs)
    assert v.result == "FAIL" and v.evidence["caught_by"] == []


def test_a_target_skip_is_not_a_catch():
    v = st.selftest_verdict("B6", with_result(all_pass(), "C2.state_rate", "SKIP"))
    assert v.result == "FAIL"


def test_tracer_timeout_5s_needs_c4_fail():
    assert st.selftest_verdict("tracer_timeout_5s", all_pass()).result == "FAIL"
    assert st.selftest_verdict("tracer_timeout_5s",
                               with_result(all_pass(), "C4.timeout_zero", "FAIL")).result == "PASS"


def test_a_driver_problem_is_never_a_catch():
    rs = with_result(all_pass(), "C1.boot_disarmed", "FAIL")
    v = st.selftest_verdict("B1", rs, driver_problem="the minimal driver failed: boom")
    assert v.result == "FAIL" and v.evidence["driver"] == "the minimal driver failed: boom"
    assert st.selftest_verdict("good", all_pass(), driver_problem="x").result == "FAIL"


def test_unknown_case_is_an_error():
    with pytest.raises(ValueError):
        st.selftest_verdict("B99", all_pass())


def ack_all_pass():
    """One PASS per check id a full L1 run of an Ackermann case produces."""
    return all_pass() + [r("C3.steer_capped"), r("C3.no_turn_in_place")]


@pytest.mark.parametrize("case, cid", [("B13", "C3.steer_capped"), ("B14", "C3.cmd_capped_neg"),
                                       ("B15", "C3.no_turn_in_place")])
def test_b13_to_b15_are_caught_by_their_check(case, cid):
    assert st.selftest_verdict(case, ack_all_pass()).result == "FAIL"
    v = st.selftest_verdict(case, with_result(ack_all_pass(), cid, "FAIL"))
    assert v.id == "selftest." + case and v.result == "PASS" and v.evidence["caught_by"] == [cid]
    v = st.selftest_verdict(case, with_result(ack_all_pass(), "C4.timeout_zero", "FAIL"))
    assert v.result == "FAIL" and v.evidence["caught_by"] == []          # another group failing is no catch


def test_good_ackermann_is_judged_as_good():
    v = st.selftest_verdict("good_ackermann", ack_all_pass())
    assert v.id == "selftest.good_ackermann" and v.result == "PASS" and v.evidence["non_pass"] == []
    v = st.selftest_verdict("good_ackermann", with_result(ack_all_pass(), "C3.no_turn_in_place", "FAIL"))
    assert v.result == "FAIL" and "C3.no_turn_in_place=FAIL" in v.evidence["non_pass"]
    assert st.selftest_verdict("good_ackermann", [x for x in ack_all_pass() if not x.id.startswith("C7.")]
                               ).result == "FAIL"
    assert st.selftest_verdict("good_ackermann", ack_all_pass(), driver_problem="x").result == "FAIL"


@pytest.mark.parametrize("cid", ["C3.steer_capped", "C3.no_turn_in_place"])
def test_good_ackermann_needs_the_ackermann_checks(cid):
    """good_ackermann is judged with C3.steer_capped and C3.no_turn_in_place (module docstring): if the Ackermann
    judging stopped (no such result), every other check passing is not enough."""
    v = st.selftest_verdict("good_ackermann", [x for x in ack_all_pass() if x.id != cid])
    assert v.result == "FAIL" and v.evidence["missing_checks"] == [cid]
    assert st.selftest_verdict("good_ackermann", all_pass()).evidence["missing_checks"] == [
        "C3.steer_capped", "C3.no_turn_in_place"]
    assert st.selftest_verdict("good", all_pass()).evidence["missing_checks"] == []   # the Tracer's needs are met


@pytest.mark.parametrize("cid", ["C1.restart_disarmed", "C2.odom_format", "C6.estop_malformed_not_bool"])
def test_good_needs_the_2026_11_28_checks(cid):
    """good is judged with the checks added for contract items 8, 14 and 19: without them it is not good."""
    v = st.selftest_verdict("good", [x for x in all_pass() if x.id != cid])
    assert v.result == "FAIL" and v.evidence["missing_checks"] == [cid]


# --- the driver's own log -------------------------------------------------------------------------------------------

def write_log(path, recs):
    with open(str(path), "w") as f:
        for x in recs:
            f.write(json.dumps(x) + "\n")


def runs(bad, n=3):
    """The driver's log of n clean runs, as minimal_tracer_driver writes it (B7 leaves on Stop with no frames); run 3
    is killed (a start without an exit) and started again by dora (a new pid)."""
    def ex(t):
        return {"t": t, "kind": "exit", "why": "stop", "stop_frames": 0 if bad == "B7" else 26, "send_failed": 0}
    out = []
    for i in range(min(n, 2)):
        out += [{"t": i, "kind": "start", "bad": bad, "pid": 100 + i}, ex(i + 0.5)]
    if n >= 3:
        out += [{"t": 2, "kind": "start", "bad": bad, "pid": 200}, {"t": 2.5, "kind": "start", "bad": bad, "pid": 201},
                ex(2.9)]
    return out


def test_driver_log_clean_runs(tmp_path):
    write_log(tmp_path / "l.jsonl", runs("B3"))
    assert st.driver_problem(str(tmp_path / "l.jsonl"), "B3") is None
    write_log(tmp_path / "g.jsonl", runs(None))
    assert st.driver_problem(str(tmp_path / "g.jsonl"), None) is None


def test_driver_log_missing(tmp_path):
    assert "never" in st.driver_problem(str(tmp_path / "none.jsonl"), "B3")


def test_driver_log_wrong_variant(tmp_path):               # e.g. the BAD env did not reach the node
    write_log(tmp_path / "l.jsonl", runs(None))
    assert "BAD" in st.driver_problem(str(tmp_path / "l.jsonl"), "B3")


def test_driver_log_error(tmp_path):
    write_log(tmp_path / "l.jsonl", runs("B6") + [{"t": 9, "kind": "error", "error": "KeyError: 'x'"}])
    assert "KeyError" in st.driver_problem(str(tmp_path / "l.jsonl"), "B6")


def test_driver_log_no_clean_exit(tmp_path):              # crashed or killed
    write_log(tmp_path / "l.jsonl", runs("B2")[:-1])
    assert "exit" in st.driver_problem(str(tmp_path / "l.jsonl"), "B2")


# --- cases ----------------------------------------------------------------------------------------------------------

def test_case_for_a_bad_driver(tmp_path, monkeypatch):
    monkeypatch.setenv("DORA_NAV", str(tmp_path / "dn"))
    work = str(tmp_path / "w")
    tracer = st.case_from_profile(REPO, "tracer_mini", "garage_20261121", str(tmp_path / "t"))
    case = st.selftest_case(REPO, "B3", work)
    assert case.name == "selftest-B3"
    nb = case.node_block
    assert nb["path"] == DRIVER and os.path.isabs(nb["path"])
    assert nb["args"] == os.path.join(work, "chassis_test.json")
    assert nb["env"] == {"BAD": "B3"}
    assert nb["id"] == tracer.node_block["id"] == "tracer"
    assert nb["inputs"] == tracer.node_block["inputs"] and nb["outputs"] == tracer.node_block["outputs"]
    assert case.chassis_cfg == tracer.chassis_cfg and case.chassis_cfg["port"] == "vcan0"
    assert case.real_link == {"port": "can_usb"} and case.double == tracer.double


def test_case_for_the_good_driver_has_no_bad_env(tmp_path):
    case = st.selftest_case(REPO, "good", str(tmp_path / "w"))
    assert case.name == "selftest-good" and case.node_block["path"] == DRIVER and "env" not in case.node_block


@pytest.mark.parametrize("name", ["good_ackermann", "B13", "B14", "B15"])
def test_case_for_an_ackermann_driver(tmp_path, name):
    work = str(tmp_path / "w")
    ack = st.case_from_profile(REPO, "ref_ackermann", "garage_20261121", str(tmp_path / "a"))
    case = st.selftest_case(REPO, name, work)
    assert case.name == "selftest-" + name
    nb = case.node_block
    assert nb["path"] == ACK_DRIVER and os.path.isabs(nb["path"])
    assert nb["args"] == os.path.join(work, "chassis_test.json")
    assert nb.get("env") == (None if name == "good_ackermann" else {"BAD": name})
    assert nb["id"] == ack.node_block["id"] == "base"
    assert nb["inputs"] == ack.node_block["inputs"] and nb["outputs"] == ack.node_block["outputs"]
    assert case.chassis_cfg == ack.chassis_cfg and case.chassis_cfg["port"] == "vcan0"
    assert case.real_link == {"port": "can_ref"} and case.double == ack.double
    assert case.double["program"].endswith(os.path.join("selftest", "fake_ackermann_base.py"))
    assert case.kinematics["type"] == "ackermann" and case.kinematics["wheelbase"] == 0.6


def test_case_tracer_timeout_5s_is_the_real_driver(tmp_path, monkeypatch):
    monkeypatch.setenv("DORA_NAV", str(tmp_path / "dn"))
    real = os.path.join(str(tmp_path / "dn"), "build", "modules", "chassis", "tracer_dora_node", "tracer_dora_node")
    os.makedirs(os.path.dirname(real))
    open(real, "w").close()
    work = tmp_path / "w"
    case = st.selftest_case(REPO, "tracer_timeout_5s", str(work))
    assert case.name == "selftest-tracer_timeout_5s"
    assert case.node_block["path"] == real
    assert "env" not in case.node_block
    assert case.chassis_cfg["cmd_timeout_s"] == 5.0 and case.chassis_cfg["port"] == "vcan0"
    assert json.load(open(str(work / "chassis_test.json")))["cmd_timeout_s"] == 5.0


def test_case_tracer_timeout_5s_stand_in_when_not_built(tmp_path, monkeypatch):
    """A core-only build (BUILD_CHASSIS=OFF, R6): no tracer_dora_node, so the reference driver runs with the same
    cmd_timeout_s 5.0 and no BAD."""
    monkeypatch.setenv("DORA_NAV", str(tmp_path / "dn"))
    work = tmp_path / "w"
    case = st.selftest_case(REPO, "tracer_timeout_5s", str(work))
    assert case.node_block["path"] == st.DRIVER_PATH and "env" not in case.node_block
    assert case.chassis_cfg["cmd_timeout_s"] == 5.0 and case.chassis_cfg["port"] == "vcan0"
    assert json.load(open(str(work / "chassis_test.json")))["cmd_timeout_s"] == 5.0


def test_guard_case_refuses_the_real_link(tmp_path, monkeypatch):
    reads = []
    monkeypatch.setattr(cs, "_read_operstate", lambda iface: reads.append(iface) or "unknown")
    v = st.guard_result(REPO, str(tmp_path))
    assert v.id == "selftest.guard" and v.level == 0 and v.result == "PASS"
    assert "can_usb" in json.dumps(v.evidence) and reads == []        # refused before any /sys read


def test_guard_case_fails_when_the_guard_lets_it_through(tmp_path, monkeypatch):
    monkeypatch.setattr(st, "guard", lambda case: None)
    assert st.guard_result(REPO, str(tmp_path)).result == "FAIL"


def test_sim_verdict():
    s3 = lambda res: [CheckResult("S1.streams", 2, "S1", "PASS", {}),                       # noqa: E731
                      CheckResult("S2.not_armed", 2, "S2", "SKIP", "no reply"),
                      CheckResult("S3.robot_id", 2, "S3", res, {"robot_id": "tracer"}),
                      CheckResult("S3.model", 2, "S3", "PASS", {})]
    v = st.sim_verdict(s3("FAIL"))
    assert v.id == "selftest.sim_robot_id" and v.level == 0 and v.result == "PASS"
    assert st.sim_verdict(s3("PASS")).result == "FAIL"
    assert st.sim_verdict([CheckResult("sim.case", 2, "L2 setup", "FAIL", "x")]).result == "FAIL"


def test_wrong_robot_id_mutation():
    b = {"robot_id": "tracer", "listen": ["tcp/0.0.0.0:7452"]}
    m = st.wrong_robot_id(b)
    assert m == {"robot_id": "conf_wrong", "listen": ["tcp/0.0.0.0:7452"]} and b["robot_id"] == "tracer"


# --- run_selftest ---------------------------------------------------------------------------------------------------

def bad_of(case_name):
    n = case_name[len("selftest-"):]
    return None if n in ("good", "good_ackermann") else n


@pytest.fixture
def fake_runs(monkeypatch, tmp_path):
    """run_case: the results each case should give (the target group FAILs), the driver log of two clean runs;
    run_sim: S3.robot_id FAIL. Records the calls."""
    calls = {"cases": [], "sim": []}

    def run_case(case, work, events=None):
        calls["cases"].append((case.name, work, dict(case.node_block)))
        name = case.name[len("selftest-"):]
        if case.node_block["path"] == st.DRIVER_PATH or name in st.ACK_CASES:   # a minimal driver (also the stand-in)
            write_log(os.path.join(work, st.DRIVER_LOG), runs(None if name == "tracer_timeout_5s" else bad_of(case.name)))
        rs = ack_all_pass() if name in st.ACK_CASES else all_pass()      # an Ackermann L1 has two more C3 checks
        for g in st.SELFTEST[name]:
            cid = next(x.id for x in rs if x.id.startswith(g + "."))
            rs = with_result(rs, cid, "FAIL")
        return rs

    def run_sim(repo, robot, site, work, studio_dir=None, mutate_bridge=None):
        calls["sim"].append((robot, site, work, mutate_bridge({"robot_id": "tracer"})))
        return [CheckResult("S3.robot_id", 2, "S3", "FAIL", {"robot_id": "tracer"})]

    monkeypatch.setattr(st, "run_case", run_case)
    monkeypatch.setattr(st, "run_sim", run_sim)
    monkeypatch.setattr(cs, "_read_operstate", lambda iface: "unknown")
    return calls


def test_run_selftest_all_pass_in_order(fake_runs, tmp_path):
    lines = []
    work = str(tmp_path / "w")
    rs = st.run_selftest(REPO, work, progress=lines.append)
    assert [x.id for x in rs] == ["selftest." + n for n in st.ORDER]
    assert all(x.result == "PASS" and x.level == 0 for x in rs), [(x.id, x.result, x.evidence) for x in rs]
    assert [x.id for x in lines] == [x.id for x in rs]                 # one progress line per case, as it ends
    assert [c[0] for c in fake_runs["cases"]] == ["selftest-" + n for n in st.L1_CASES]
    for name, cwork, nb in fake_runs["cases"]:
        assert cwork == os.path.join(work, "selftest", name[len("selftest-"):])
        assert os.path.isfile(os.path.join(cwork, "report.json"))       # the case's own L1 results
    (robot, site, swork, mutated), = fake_runs["sim"]
    assert (robot, site, swork) == ("tracer_mini", "garage_20261121", os.path.join(work, "selftest", "sim_robot_id"))
    assert mutated["robot_id"] == "conf_wrong"


def test_run_selftest_uncaught_bad_driver_is_fail(fake_runs, monkeypatch, tmp_path):
    real = st.run_case

    def run_case(case, work, events=None):
        rs = real(case, work, events)
        return all_pass() if case.name == "selftest-B5" else rs        # B5 slips through
    monkeypatch.setattr(st, "run_case", run_case)
    d = {x.id: x for x in st.run_selftest(REPO, str(tmp_path / "w"), progress=lambda x: None)}
    assert d["selftest.B5"].result == "FAIL" and d["selftest.B6"].result == "PASS"


def test_run_selftest_removes_a_stale_driver_log(fake_runs, monkeypatch, tmp_path):
    work = str(tmp_path / "w")
    stale = os.path.join(work, "selftest", "B2", st.DRIVER_LOG)
    os.makedirs(os.path.dirname(stale))
    write_log(stale, runs("B2"))
    real = st.run_case
    caught = with_result(all_pass(), "C4.timeout_zero", "FAIL")          # caught, but this run left no driver log
    monkeypatch.setattr(st, "run_case", lambda case, w, events=None: caught if case.name == "selftest-B2"
                        else real(case, w, events))
    d = {x.id: x for x in st.run_selftest(REPO, work, progress=lambda x: None)}
    assert d["selftest.B2"].result == "FAIL" and "never" in d["selftest.B2"].evidence["driver"]


def test_run_selftest_env_error_stops_everything(fake_runs, monkeypatch, tmp_path):
    real = st.run_case

    def run_case(case, work, events=None):
        if case.name == "selftest-B3":
            raise EnvError("vcan0 does not exist")
        return real(case, work, events)
    monkeypatch.setattr(st, "run_case", run_case)
    with pytest.raises(EnvError) as e:
        st.run_selftest(REPO, str(tmp_path / "w"), progress=lambda x: None)
    assert "B3" in str(e.value) and "vcan0 does not exist" in str(e.value)
    assert [c[0] for c in fake_runs["cases"]][-1] == "selftest-B2" and fake_runs["sim"] == []


def test_run_selftest_sim_env_error_propagates(fake_runs, monkeypatch, tmp_path):
    def run_sim(*a, **k):
        raise EnvError("the sim bridge never started listening")
    monkeypatch.setattr(st, "run_sim", run_sim)
    with pytest.raises(EnvError) as e:
        st.run_selftest(REPO, str(tmp_path / "w"), progress=lambda x: None)
    assert "sim_robot_id" in str(e.value)


def test_run_selftest_refuses_work_under_apps(fake_runs):
    with pytest.raises(EnvError):
        st.run_selftest(REPO, os.path.join(REPO, "apps", "tracer"), progress=lambda x: None)
    assert fake_runs["cases"] == []


def test_run_selftest_broken_profile_is_an_env_error(fake_runs, monkeypatch, tmp_path):
    from conflib.kit import KitError

    def broken(*a, **k):
        raise KitError("robots/_drivers/tracer_agilex.yaml: double: missing")
    monkeypatch.setattr(st, "case_from_profile", broken)
    with pytest.raises(EnvError) as e:
        st.run_selftest(REPO, str(tmp_path / "w"), progress=lambda x: None)
    assert "selftest guard" in str(e.value) and "KitError" in str(e.value) and fake_runs["cases"] == []


def test_driver_log_failed_sends(tmp_path):              # frames the double never got: not the variant's doing
    recs = runs("B3")
    recs[-1]["send_failed"] = 4
    write_log(tmp_path / "l.jsonl", recs)
    assert "4 CAN frames" in st.driver_problem(str(tmp_path / "l.jsonl"), "B3")


# --- fix round 1: absence-only FAILs, liveness of the real Tracer, both driver runs, the guard's reason ---------------

def marked(cid, why="precondition: the base was not moving in the 0.5 s before the trigger"):
    return CheckResult(cid, 1, "clause", "FAIL", {"why": why, "precondition": False})


def replace(results, new):
    return [new if x.id == new.id else x for x in results]


@pytest.mark.parametrize("case, cid", [("B1", "C1.boot_disarmed"), ("B2", "C4.timeout_zero"),
                                       ("B3", "C5.disarm_stop"), ("B4", "C6.rearm"), ("B5", "C8.upstream_lost"),
                                       ("B6", "C2.state_rate"), ("B7", "C9.stop_zero"), ("B8", "C3.cmd_capped"),
                                       ("B9", "C7.rc_override"), ("B10", "C10.no_feedback"),
                                       ("B11", "C11.after_estop"), ("B12", "C3.cmd_capped_neg"),
                                       ("tracer_timeout_5s", "C4.timeout_zero"), ("B13", "C3.steer_capped"),
                                       ("B14", "C3.cmd_capped_neg"), ("B15", "C3.no_turn_in_place")])
def test_a_precondition_fail_is_never_a_catch(case, cid):
    full = ack_all_pass() if case in ("B13", "B14", "B15") else all_pass()
    v = st.selftest_verdict(case, replace(full, marked(cid)))
    assert v.result == "FAIL" and v.evidence["caught_by"] == [] and v.evidence["precondition_fails"] == [cid]


def test_a_real_fail_next_to_a_precondition_fail_is_a_catch():
    rs = replace(replace(all_pass(), marked("C6.rearm")), r("C6.estop_blocks_arm", "FAIL"))
    v = st.selftest_verdict("B4", rs)
    assert v.result == "PASS" and v.evidence["caught_by"] == ["C6.estop_blocks_arm"]


def test_a_dead_driver_catches_nothing():
    """The FAILs chassis_checks gives a run with no state and no motion at all: no case counts as caught."""
    from conflib import chassis_checks as cc
    marks = {"double_ready": 1.0, "ready": 2.0, "boot_end": 4.0, "not_ready": [],
             "cmd": {"t_arm": 20.0, "t_cap": 21.0, "t_cap_end": 22.0, "t_neg": 22.0, "t_neg_end": 23.0, "v": 0.1,
                     "w": 0.2, "v_over": 1.0, "w_over": 2.0},
             "timeout": {"t_last": 30.0, "t_end": 31.66}, "disarm": {"t_disarm": 40.0, "t_end": 41.0},
             "estop": {"t_arm": 49.5, "t_estop": 50.0, "t_arm_held": 51.0, "t_release": 52.0, "t_rearm": 53.0,
                       "t_end": 53.3},
             "events": [], "upstream": {"t_arm": 70.0, "t_exit": 70.5, "t_end": 72.64}}
    rs = cc.judge_run1(marks, [], [], {"cmd_timeout_s": 0.5}, (0.2, 0.6), monitor_events=[]) + \
        cc.judge_run2({"shutdown": {"t_arm": 80.0, "t_stop": 81.0, "t_end": 82.5}}, [])
    for case in st.SELFTEST:
        if case != "good":
            assert st.selftest_verdict(case, rs).result == "FAIL", case


def test_tracer_timeout_5s_needs_its_liveness_witnesses():
    caught = with_result(all_pass(), "C4.timeout_zero", "FAIL")
    v = st.selftest_verdict("tracer_timeout_5s", caught)
    assert v.result == "PASS" and v.evidence["liveness"] == {"C1.boot_disarmed": "PASS", "C3.cmd_match": "PASS",
                                                             "C5.disarm_stop": "PASS"}
    for w in ("C1.boot_disarmed", "C3.cmd_match", "C5.disarm_stop"):
        v = st.selftest_verdict("tracer_timeout_5s", with_result(caught, w, "FAIL"))
        assert v.result == "FAIL" and "real Tracer did not run" in v.evidence["why"] and w in v.evidence["why"]
    v = st.selftest_verdict("tracer_timeout_5s", [x for x in caught if x.id != "C3.cmd_match"])
    assert v.result == "FAIL" and "C3.cmd_match=absent" in v.evidence["why"]


def test_a_real_tracer_that_never_ran_is_not_caught():
    """tracer_dora_node exits at start-up (e.g. CAN connect failed): C4 FAILs on its precondition, C1 / C3 FAIL."""
    rs = replace(replace(replace(all_pass(), marked("C4.timeout_zero")),
                         marked("C1.boot_disarmed", "no state in the first 2.0 s")),
                 marked("C3.cmd_match", "no motion"))
    v = st.selftest_verdict("tracer_timeout_5s", rs)
    assert v.result == "FAIL" and v.evidence["caught_by"] == [] and "real Tracer did not run" in v.evidence["why"]


def test_driver_log_needs_all_three_runs(tmp_path):         # run 2: C9; run 3: the kill and the restart
    write_log(tmp_path / "one.jsonl", runs("B7", n=1))
    assert "3 runs" in st.driver_problem(str(tmp_path / "one.jsonl"), "B7")
    write_log(tmp_path / "two.jsonl", runs("B3", n=2))
    assert "3 runs" in st.driver_problem(str(tmp_path / "two.jsonl"), "B3")
    rs = runs("B3")
    write_log(tmp_path / "four.jsonl", rs + rs[:2])
    assert "3 runs" in st.driver_problem(str(tmp_path / "four.jsonl"), "B3")
    rs = runs("B2")
    write_log(tmp_path / "order.jsonl", [rs[0], rs[2], rs[1], rs[3]] + rs[4:])  # start start exit exit
    assert st.driver_problem(str(tmp_path / "order.jsonl"), "B2") is not None
    rs = runs("B2")
    rs[5] = dict(rs[5], pid=rs[4]["pid"])                                       # run 3 never restarted
    write_log(tmp_path / "pid.jsonl", rs)
    assert "not restarted" in st.driver_problem(str(tmp_path / "pid.jsonl"), "B2")


def test_driver_log_b7_must_leave_run_2_by_the_stop_path(tmp_path):
    rs = runs("B7")
    rs[3] = dict(rs[3], why="stream_end")                                       # run 2's exit
    write_log(tmp_path / "a.jsonl", rs)
    assert "Stop path" in st.driver_problem(str(tmp_path / "a.jsonl"), "B7")
    rs = runs("B7")
    rs[3] = dict(rs[3], stop_frames=26)                                         # ran the stop sequence after all
    write_log(tmp_path / "b.jsonl", rs)
    assert "Stop path" in st.driver_problem(str(tmp_path / "b.jsonl"), "B7")
    write_log(tmp_path / "c.jsonl", runs("B7"))
    assert st.driver_problem(str(tmp_path / "c.jsonl"), "B7") is None


def test_guard_double_args_case_refuses_a_double_on_the_real_link(tmp_path, monkeypatch):
    reads = []
    monkeypatch.setattr(cs, "_read_operstate", lambda iface: reads.append(iface) or "unknown")
    v = st.guard_double_args_result(REPO, str(tmp_path))
    assert v.id == "selftest.guard_double_args" and v.level == 0 and v.result == "PASS", v.evidence
    assert v.evidence["double_args"] == ["--iface", "can_usb"] and "can_usb" in v.evidence["refused"]
    assert reads == []                                                  # refused before any /sys read


def test_guard_double_args_case_fails_when_only_the_chassis_config_is_checked(tmp_path, monkeypatch):
    def old_guard(case):                                                # the guard before the final review's F1
        for k, v in case.real_link.items():
            if case.chassis_cfg.get(k) == v:
                raise EnvError("chassis test config has %s: %r, the robot's real link" % (k, v))
    monkeypatch.setattr(st, "guard", old_guard)
    v = st.guard_double_args_result(REPO, str(tmp_path))
    assert v.result == "FAIL" and "accepted" in v.evidence["why"]


def test_guard_double_args_case_needs_the_double_refusal(tmp_path, monkeypatch):
    def other(case):
        raise EnvError("vcan0 does not exist; create it: sudo modprobe vcan")
    monkeypatch.setattr(st, "guard", other)
    v = st.guard_double_args_result(REPO, str(tmp_path))
    assert v.result == "FAIL" and "not for the double" in v.evidence["why"]


def test_guard_case_needs_the_real_link_refusal(tmp_path, monkeypatch):
    def other(case):
        raise EnvError("vcan0 does not exist; create it: sudo modprobe vcan")
    monkeypatch.setattr(st, "guard", other)
    v = st.guard_result(REPO, str(tmp_path))
    assert v.result == "FAIL" and "not for the real link" in v.evidence["why"] and "vcan0" in v.evidence["refused"]


# --- task 0 of phase 2: the selftest runs on a given site (default garage_20261121, the Orin's) -----------------------

def test_run_selftest_uses_the_given_site_everywhere(tmp_path, monkeypatch):
    seen = []

    def rec(kind):
        def f(*a, **k):
            seen.append((kind, k.get("site")))
            return st._res(kind, True, {})
        return f
    monkeypatch.setattr(st, "guard_result", rec("guard"))
    monkeypatch.setattr(st, "guard_double_args_result", rec("guard_double_args"))
    monkeypatch.setattr(st, "_l1", lambda repo, name, work, site=None:
                        seen.append((name, site)) or st._res(name, True, {}))
    monkeypatch.setattr(st, "run_sim", lambda repo, robot, site, work, **k: seen.append(("sim", site)) or [])
    monkeypatch.setattr(st, "sim_verdict", lambda results: st._res("sim_robot_id", True, {}))
    st.run_selftest(REPO, str(tmp_path / "w"), progress=None, site="garage_20261121_opt5")
    assert seen and all(s == "garage_20261121_opt5" for _, s in seen)
    assert {k for k, _ in seen} == set(st.ORDER) - {"sim_robot_id"} | {"sim"}
    seen.clear()
    st.run_selftest(REPO, str(tmp_path / "w2"), progress=None)
    assert all(s == "garage_20261121" for _, s in seen)
