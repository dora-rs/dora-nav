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
ALL_GROUPS = ["C%d" % n for n in range(1, 12)]


def r(cid, result="PASS", level=1):
    return CheckResult(cid, level, "clause", result, {})


def all_pass():
    """One PASS per check id a full L1 run of the Tracer produces."""
    ids = ["C1.boot_disarmed", "C2.state_rate", "C10.no_feedback", "C10.low_battery", "C3.cmd_match",
           "C3.cmd_capped", "C4.timeout_zero", "C5.disarm_stop", "C11.after_disarm", "C6.estop_stop",
           "C6.estop_blocks_arm", "C11.after_estop", "C6.rearm", "C7.base_silent", "C11.after_base_silent",
           "C7.rc_override", "C11.after_rc_override", "C7.base_fault", "C11.after_base_fault", "C8.upstream_lost",
           "C9.stop_zero"]
    return [r(i) for i in ids]


def with_result(results, cid, result):
    return [CheckResult(x.id, x.level, x.clause, result if x.id == cid else x.result, x.evidence) for x in results]


# --- the table ------------------------------------------------------------------------------------------------------

def test_selftest_table_is_the_plans():
    assert st.SELFTEST == {"good": set(), "B1": {"C1"}, "B2": {"C4"}, "B3": {"C5"}, "B4": {"C6"}, "B5": {"C8"},
                           "B6": {"C2"}, "B7": {"C9"}, "B8": {"C3"}, "tracer_timeout_5s": {"C4"}}


def test_every_bad_driver_targets_one_group_of_c1_to_c9():
    bads = [k for k in st.SELFTEST if k.startswith("B")]
    assert bads == ["B%d" % n for n in range(1, 9)]
    for k in bads:
        assert len(st.SELFTEST[k]) == 1, k
        (g,) = st.SELFTEST[k]
        assert g in {"C%d" % n for n in range(1, 10)}, (k, g)
    assert len({next(iter(st.SELFTEST[k])) for k in bads}) == 8          # eight different rules


def test_order_is_guard_good_bad_timeout_sim():
    assert st.ORDER == ("guard", "good", "B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8", "tracer_timeout_5s",
                        "sim_robot_id")
    assert set(st.L1_CASES) == set(st.SELFTEST)


def test_the_driver_exists_and_shares_the_log_name():
    import importlib.util
    assert st.DRIVER_PATH == DRIVER and os.path.isfile(DRIVER)
    spec = importlib.util.spec_from_file_location("minimal_tracer_driver_t", DRIVER)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    assert m.LOG_NAME == st.DRIVER_LOG and m.BADS == tuple("B%d" % n for n in range(1, 9))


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
        st.selftest_verdict("B9", all_pass())


# --- the driver's own log -------------------------------------------------------------------------------------------

def write_log(path, recs):
    with open(str(path), "w") as f:
        for x in recs:
            f.write(json.dumps(x) + "\n")


def runs(bad, n=2):
    out = []
    for i in range(n):
        out += [{"t": i, "kind": "start", "bad": bad}, {"t": i + 0.5, "kind": "exit", "why": "stop"}]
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


def test_case_tracer_timeout_5s_is_the_real_driver(tmp_path, monkeypatch):
    monkeypatch.setenv("DORA_NAV", str(tmp_path / "dn"))
    work = tmp_path / "w"
    case = st.selftest_case(REPO, "tracer_timeout_5s", str(work))
    assert case.name == "selftest-tracer_timeout_5s"
    assert case.node_block["path"] == os.path.join(str(tmp_path / "dn"), "build", "modules", "chassis",
                                                   "tracer_dora_node", "tracer_dora_node")
    assert "env" not in case.node_block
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
    return None if n == "good" else n


@pytest.fixture
def fake_runs(monkeypatch, tmp_path):
    """run_case: the results each case should give (the target group FAILs), the driver log of two clean runs;
    run_sim: S3.robot_id FAIL. Records the calls."""
    calls = {"cases": [], "sim": []}

    def run_case(case, work, events=None):
        calls["cases"].append((case.name, work, dict(case.node_block)))
        name = case.name[len("selftest-"):]
        if name != "tracer_timeout_5s":
            write_log(os.path.join(work, st.DRIVER_LOG), runs(bad_of(case.name)))
        rs = all_pass()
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
