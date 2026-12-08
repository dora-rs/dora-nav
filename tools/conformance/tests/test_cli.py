import json
import os
import signal
import subprocess
import sys
import time

import pytest

import run as runmod
from conflib.report import CheckResult, EnvError

HERE = os.path.dirname(os.path.abspath(__file__))
RUN = os.path.join(os.path.dirname(HERE), "run.py")


def run(*args):
    return subprocess.run([sys.executable, RUN] + list(args), capture_output=True, text=True)


def test_check_level0(tmp_path):
    rep = tmp_path / "r.json"
    p = run("check", "--robot", "tracer_mini", "--site", "garage_20261121", "--level", "0",
            "--work", str(tmp_path / "w"), "--report", str(rep))
    assert p.returncode == 0, p.stdout + p.stderr
    d = json.load(open(rep))
    assert d["level"] == 0 and d["meta"]["exceptions"] == []
    assert "level: L0" in p.stdout


def _l0_pass(*a):
    return [CheckResult("static.x", 0, "L0", "PASS", "ok")]


def _check(tmp_path, level):
    return runmod.main(["check", "--robot", "tracer_mini", "--site", "garage_20261121", "--level", str(level),
                        "--work", str(tmp_path / "w"), "--report", str(tmp_path / "r.json")])


def test_level1_env_error_exit2(tmp_path, monkeypatch, capsys):
    def l1(*a):
        raise EnvError("vcan0 does not exist")
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    monkeypatch.setitem(runmod.GROUPS, 1, l1)
    assert _check(tmp_path, 1) == 2
    err = capsys.readouterr().err
    assert "vcan0 does not exist" in err and "Traceback" not in err
    assert not (tmp_path / "r.json").exists()


def test_level1_all_pass_exit0(tmp_path, monkeypatch, capsys):
    seen = []
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    monkeypatch.setitem(runmod.GROUPS, 1, lambda repo, robot, site, work: seen.append((robot, site, work)) or
                        [CheckResult("C1.boot_disarmed", 1, "rule 1", "PASS", {})])
    assert _check(tmp_path, 1) == 0
    assert seen == [("tracer_mini", "garage_20261121", str(tmp_path / "w"))]
    assert json.load(open(str(tmp_path / "r.json")))["level"] == 1
    assert "level: L1" in capsys.readouterr().out


def _head():
    return subprocess.run(["git", "-C", runmod.REPO, "rev-parse", "HEAD"], stdout=subprocess.PIPE,
                          universal_newlines=True).stdout.strip()


def test_check_report_meta_has_provenance_and_time(tmp_path, monkeypatch):      # final review F10 / F11
    import time
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    t0 = time.time()
    assert _check(tmp_path, 0) == 0
    meta = json.load(open(str(tmp_path / "r.json")))["meta"]
    assert meta["provenance"]["git_head"] == _head() and isinstance(meta["provenance"]["dirty"], list)
    assert t0 <= meta["time"] <= time.time()


def test_selftest_report_meta_has_provenance(tmp_path, monkeypatch):
    monkeypatch.setattr(runmod, "run_selftest", lambda *a, **k: [_st("guard")])
    _selftest(tmp_path)
    meta = json.load(open(str(tmp_path / "w" / "selftest_report.json")))["meta"]
    assert meta["provenance"]["git_head"] == _head()


def test_level1_fail_exit1(tmp_path, monkeypatch):
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    monkeypatch.setitem(runmod.GROUPS, 1, lambda *a: [CheckResult("C4.timeout_zero", 1, "rule 2", "FAIL", {})])
    assert _check(tmp_path, 1) == 1
    assert json.load(open(str(tmp_path / "r.json")))["level"] == 0


def test_level0_does_not_run_l1(tmp_path, monkeypatch):
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    monkeypatch.setitem(runmod.GROUPS, 1, lambda *a: pytest.fail("L1 must not run for --level 0"))
    assert _check(tmp_path, 0) == 0


def test_level2_is_the_sim_suite():
    from conflib.sim_suite import run_sim
    assert runmod.GROUPS[2] is run_sim


def _l1_pass(*a):
    return [CheckResult("C1.boot_disarmed", 1, "rule 1", "PASS", {})]


def test_level2_runs_l0_l1_l2_in_order_exit0(tmp_path, monkeypatch, capsys):
    seen = []
    for lv, fn in ((0, _l0_pass), (1, _l1_pass),
                   (2, lambda *a: [CheckResult("S1.streams", 2, "L2 S1", "PASS", {})])):
        monkeypatch.setitem(runmod.GROUPS, lv, lambda repo, robot, site, work, lv=lv, fn=fn:
                            seen.append((lv, robot, site, work)) or fn())
    assert _check(tmp_path, 2) == 0
    w = str(tmp_path / "w")
    assert seen == [(0, "tracer_mini", "garage_20261121", w), (1, "tracer_mini", "garage_20261121", w),
                    (2, "tracer_mini", "garage_20261121", w)]
    assert json.load(open(str(tmp_path / "r.json")))["level"] == 2
    assert "level: L2" in capsys.readouterr().out


def test_level2_env_error_exit2(tmp_path, monkeypatch, capsys):
    def l2(*a):
        raise EnvError("Studio binary: /s/examples/dviz_cmd missing")
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    monkeypatch.setitem(runmod.GROUPS, 1, _l1_pass)
    monkeypatch.setitem(runmod.GROUPS, 2, l2)
    assert _check(tmp_path, 2) == 2
    err = capsys.readouterr().err
    assert "dviz_cmd missing" in err and "Traceback" not in err
    assert not (tmp_path / "r.json").exists()


def test_level2_skip_is_not_reached_exit1(tmp_path, monkeypatch):     # a site without test_goals
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    monkeypatch.setitem(runmod.GROUPS, 1, _l1_pass)
    monkeypatch.setitem(runmod.GROUPS, 2, lambda *a: [CheckResult("S1.streams", 2, "L2 S1", "PASS", {}),
                                                      CheckResult("S2.goal", 2, "L2 S2", "SKIP", "no test_goals")])
    assert _check(tmp_path, 2) == 1
    assert json.load(open(str(tmp_path / "r.json")))["level"] == 1


def test_level1_does_not_run_l2(tmp_path, monkeypatch):
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    monkeypatch.setitem(runmod.GROUPS, 1, _l1_pass)
    monkeypatch.setitem(runmod.GROUPS, 2, lambda *a: pytest.fail("L2 must not run for --level 1"))
    assert _check(tmp_path, 1) == 0


def test_level4_not_implemented_runs_nothing(tmp_path, monkeypatch, capsys):
    for lv in (0, 1, 2):
        monkeypatch.setitem(runmod.GROUPS, lv, lambda *a: pytest.fail("nothing may run"))
    assert _check(tmp_path, 4) == 2
    assert "not implemented yet" in capsys.readouterr().err


TRACER_KIT = "kit_version: 1\nrobot: tracer_mini\nstack: lio3d\nclaims: 2\n"


@pytest.mark.parametrize("cid, lv", [("static.double", 0), ("C4.timeout_zero", 1), ("C7.base_silent", 1)])
def test_self_approved_exception_outside_the_allow_list_exempts_nothing(tmp_path, monkeypatch, cid, lv):
    """Final review F2: approved exceptions for static.double, C4.timeout_zero and C7.base_silent became EXEMPT and the
    level was still reached. Now load_kit refuses them (static.kit FAILs in a real run) and nothing is exempted."""
    repo = tmp_path / "repo"
    (repo / "robots" / "tracer_mini").mkdir(parents=True)
    (repo / "robots" / "tracer_mini" / "kit.yaml").write_text(
        TRACER_KIT + "exceptions:\n  - {check: %s, reason: r, approved_by: me}\n" % cid)
    monkeypatch.setitem(runmod.GROUPS, 0, lambda *a: [CheckResult(cid if lv == 0 else "static.x", 0, "L0",
                                                                  "FAIL" if lv == 0 else "PASS", "x")])
    monkeypatch.setitem(runmod.GROUPS, 1, lambda *a: [CheckResult(cid, 1, "rule", "FAIL", {})] if lv == 1 else
                        _l1_pass())
    rc = runmod.main(["check", "--robot", "tracer_mini", "--site", "garage_20261121", "--level", "1",
                      "--work", str(tmp_path / "w"), "--report", str(tmp_path / "r.json"), "--repo", str(repo)])
    d = json.load(open(str(tmp_path / "r.json")))
    assert rc == 1 and d["level"] != 1
    assert [r["result"] for r in d["results"] if r["id"] == cid] == ["FAIL"]
    assert not any(r["result"] == "EXEMPT" for r in d["results"])


def test_live_exit2():
    assert run("live").returncode == 2


def _selftest(tmp_path, *extra):
    return runmod.main(["selftest", "--work", str(tmp_path / "w")] + list(extra))


def _st(name, result="PASS"):
    return CheckResult("selftest." + name, 0, "selftest", result, {})


def test_selftest_all_pass_exit0(tmp_path, monkeypatch, capsys):
    seen = []
    monkeypatch.setattr(runmod, "run_selftest", lambda repo, work, progress=None, site=None:
                        seen.append((repo, work, site)) or [_st("guard"), _st("good"), _st("B1")])
    assert _selftest(tmp_path) == 0
    assert seen == [(runmod.REPO, str(tmp_path / "w"), "garage_20261121")]
    d = json.load(open(str(tmp_path / "w" / "selftest_report.json")))
    assert [x["id"] for x in d["results"]] == ["selftest.guard", "selftest.good", "selftest.B1"]
    assert d["meta"]["kind"] == "selftest"
    assert "selftest: 3/3 PASS" in capsys.readouterr().out


def test_selftest_prints_one_line_per_case_as_it_ends(tmp_path, monkeypatch, capsys):
    def fake(repo, work, progress=None, site=None):
        rs = [_st("guard"), _st("good", "FAIL")]
        for x in rs:
            progress(x)
        return rs
    monkeypatch.setattr(runmod, "run_selftest", fake)
    assert _selftest(tmp_path) == 1
    out = capsys.readouterr().out.splitlines()
    assert out[0].startswith("PASS selftest.guard") and out[1].startswith("FAIL selftest.good")


def test_selftest_a_fail_exit1(tmp_path, monkeypatch):
    monkeypatch.setattr(runmod, "run_selftest", lambda *a, **k: [_st("guard"), _st("B5", "FAIL")])
    assert _selftest(tmp_path, "--report", str(tmp_path / "r.json")) == 1
    assert json.load(open(str(tmp_path / "r.json")))["results"][1]["result"] == "FAIL"


def test_selftest_no_results_is_not_a_pass(tmp_path, monkeypatch):
    monkeypatch.setattr(runmod, "run_selftest", lambda *a, **k: [])
    assert _selftest(tmp_path) == 1


def test_selftest_env_error_exit2(tmp_path, monkeypatch, capsys):
    def fake(*a, **k):
        raise EnvError("selftest B3: vcan0 does not exist")
    monkeypatch.setattr(runmod, "run_selftest", fake)
    assert _selftest(tmp_path) == 2
    err = capsys.readouterr().err
    assert "vcan0 does not exist" in err and "Traceback" not in err
    assert not (tmp_path / "w" / "selftest_report.json").exists()


def test_selftest_work_under_apps_refused(tmp_path, monkeypatch):
    monkeypatch.setattr(runmod, "run_selftest", lambda *a, **k: pytest.fail("nothing may run"))
    repo = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
    assert runmod.main(["selftest", "--work", os.path.join(repo, "apps", "tracer")]) == 2


def test_selftest_report_level_is_null(tmp_path, monkeypatch):     # final review F9: not "reached L0"
    monkeypatch.setattr(runmod, "run_selftest", lambda *a, **k: [_st("guard"), _st("good")])
    assert _selftest(tmp_path) == 0
    d = json.load(open(str(tmp_path / "w" / "selftest_report.json")))
    assert "level" in d and d["level"] is None


# --- final review F4: a crash is exit 2 ("internal error, not a verdict"), never exit 1 (FAIL) ------------------------

def _crash(exc):
    def fn(*a, **k):
        raise exc
    return fn


@pytest.mark.parametrize("exc", [KeyError("lidar"), OSError(2, "No such file or directory"),
                                 RuntimeError("boom")])
def test_check_internal_error_is_exit2_not_a_fail(tmp_path, monkeypatch, capsys, exc):
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    monkeypatch.setitem(runmod.GROUPS, 1, _crash(exc))
    assert _check(tmp_path, 1) == 2
    err = capsys.readouterr().err
    assert "internal error (not a verdict): %s: %s" % (type(exc).__name__, exc) in err
    assert "Traceback" in err
    assert not (tmp_path / "r.json").exists()


def test_selftest_internal_error_is_exit2(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(runmod, "run_selftest", _crash(OSError(28, "No space left on device")))
    assert _selftest(tmp_path) == 2
    err = capsys.readouterr().err
    assert "internal error (not a verdict): OSError" in err and "Traceback" in err


def test_selftest_report_write_error_is_exit2(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(runmod, "run_selftest", lambda *a, **k: [_st("guard")])
    monkeypatch.setattr(runmod, "write_report", _crash(OSError(28, "No space left on device")))
    assert _selftest(tmp_path) == 2


def test_live_internal_error_is_exit2(tmp_path, monkeypatch, capsys):
    from conflib import live
    monkeypatch.setattr(live, "_dispatch", _crash(ValueError("bad row")))
    assert runmod.main(["live", "preflight", "--robot", "tracer_mini", "--work", str(tmp_path / "w")]) == 2
    assert "internal error (not a verdict): ValueError: bad row" in capsys.readouterr().err


def test_selftest_is_wired_to_the_selftest_module():
    from conflib.selftest import run_selftest
    assert runmod.run_selftest is run_selftest


def test_unknown_robot_is_fail_not_crash(tmp_path):
    p = run("check", "--robot", "nope", "--site", "garage_20261121", "--level", "0", "--work", str(tmp_path / "w"))
    assert p.returncode == 1 and "static.profile" in p.stdout


def test_work_under_apps_refused(tmp_path):
    repo = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
    gen = os.path.join(repo, "apps", "tracer", "gen")
    before = sorted(os.listdir(gen)) if os.path.isdir(gen) else None
    p = run("check", "--robot", "tracer_mini", "--site", "garage_20261121", "--level", "0",
            "--work", os.path.join(repo, "apps", "tracer"), "--report", str(tmp_path / "r.json"))
    assert p.returncode == 2 and "apps" in p.stderr and "Traceback" not in p.stderr
    assert (sorted(os.listdir(gen)) if os.path.isdir(gen) else None) == before


def test_unwritable_report_exit2(tmp_path):
    blocker = tmp_path / "file"
    blocker.write_text("x")
    p = run("check", "--robot", "tracer_mini", "--site", "garage_20261121", "--level", "0",
            "--work", str(tmp_path / "w"), "--report", str(blocker / "r.json"))
    assert p.returncode == 2 and "Traceback" not in p.stderr and "report" in p.stderr


def test_unwritable_work_exit2(tmp_path):
    blocker = tmp_path / "file"
    blocker.write_text("x")
    p = run("check", "--robot", "tracer_mini", "--site", "garage_20261121", "--level", "0",
            "--work", str(blocker / "w"), "--report", str(tmp_path / "r.json"))
    assert p.returncode == 2 and "Traceback" not in p.stderr


def test_missing_repo_exit2(tmp_path):
    p = run("check", "--robot", "tracer_mini", "--site", "garage_20261121", "--level", "0",
            "--repo", str(tmp_path / "nope"), "--work", str(tmp_path / "w"))
    assert p.returncode == 2 and "robots" in p.stderr


# --- final fix wave 2, G1: SIGTERM / SIGHUP during check / selftest run every finally, then exit 2 --------------------

STOP_SIGNALS = (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)


@pytest.fixture
def safety_handlers():
    """Python handlers on the stop signals for the test's duration: if run.py installed none, a real kill lands here
    instead of ending pytest (the RED run). Restored afterwards; returns them."""
    hits = []

    def safety(signum, frame):
        hits.append(signum)
    before = [(s, signal.getsignal(s)) for s in STOP_SIGNALS]
    for s in STOP_SIGNALS:
        signal.signal(s, safety)
    try:
        yield {"hits": hits, "installed": {s: signal.getsignal(s) for s in STOP_SIGNALS}}
    finally:
        for s, h in before:
            signal.signal(s, h)


def _main(call):
    """call() with a KeyboardInterrupt that escapes run.main turned into a test failure (it would end pytest)."""
    try:
        return call()
    except KeyboardInterrupt:
        pytest.fail("KeyboardInterrupt escaped run.main")


def _killed_group(sig, seen, cleaned):
    """A group function that sends itself sig with a real os.kill and records that its finally (the suite's cleanup:
    dora stop, the double's end) ran."""
    def fn(*a, **k):
        seen.append(signal.getsignal(sig))
        try:
            os.kill(os.getpid(), sig)
            for _ in range(100):                   # the handler runs between bytecodes: no sleep is ever finished
                time.sleep(0.01)
            seen.append("no KeyboardInterrupt")
            return [CheckResult("C1.boot_disarmed", 1, "rule 1", "PASS", {})]
        finally:
            cleaned.append(sig)
    return fn


@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGHUP])
def test_check_signal_runs_the_cleanup_and_exits_2(tmp_path, monkeypatch, capsys, safety_handlers, sig):
    seen, cleaned = [], []
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    monkeypatch.setitem(runmod.GROUPS, 1, _killed_group(sig, seen, cleaned))
    rc = _main(lambda: _check(tmp_path, 1))
    assert seen[0] is not safety_handlers["installed"][sig], "run.py installed no handler for %s" % sig
    assert "no KeyboardInterrupt" not in seen and safety_handlers["hits"] == []
    assert rc == 2 and cleaned == [sig]
    err = capsys.readouterr().err
    assert "interrupted" in err and "not a verdict" in err and "Traceback" not in err and "internal error" not in err
    assert len(err.strip().splitlines()) == 1
    assert not (tmp_path / "r.json").exists()
    assert {s: signal.getsignal(s) for s in STOP_SIGNALS} == safety_handlers["installed"]     # restored


@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGHUP])
def test_selftest_signal_runs_the_cleanup_and_exits_2(tmp_path, monkeypatch, capsys, safety_handlers, sig):
    seen, cleaned = [], []
    monkeypatch.setattr(runmod, "run_selftest", _killed_group(sig, seen, cleaned))
    rc = _main(lambda: _selftest(tmp_path))
    assert seen[0] is not safety_handlers["installed"][sig], "run.py installed no handler for %s" % sig
    assert "no KeyboardInterrupt" not in seen and safety_handlers["hits"] == []
    assert rc == 2 and cleaned == [sig]
    err = capsys.readouterr().err
    assert "interrupted" in err and "Traceback" not in err and len(err.strip().splitlines()) == 1
    assert not (tmp_path / "w" / "selftest_report.json").exists()
    assert {s: signal.getsignal(s) for s in STOP_SIGNALS} == safety_handlers["installed"]


def test_a_second_signal_during_the_cleanup_is_ignored(tmp_path, monkeypatch, capsys, safety_handlers):
    """As live goal: the first stop signal counts; later ones (here SIGHUP, then SIGINT inside the cleanup) do not
    cut the cleanup short."""
    cleaned = []

    def l1(*a):
        try:
            os.kill(os.getpid(), signal.SIGTERM)
            for _ in range(100):
                time.sleep(0.01)
        finally:
            os.kill(os.getpid(), signal.SIGHUP)
            os.kill(os.getpid(), signal.SIGINT)
            time.sleep(0.05)
            cleaned.append("dora stop")
            cleaned.append("double closed")
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    monkeypatch.setitem(runmod.GROUPS, 1, l1)
    assert _main(lambda: _check(tmp_path, 1)) == 2
    assert cleaned == ["dora stop", "double closed"] and safety_handlers["hits"] == []
    assert {s: signal.getsignal(s) for s in STOP_SIGNALS} == safety_handlers["installed"]


def test_keyboard_interrupt_is_not_an_internal_error(tmp_path, monkeypatch, capsys):
    """5062427's catch-all (except Exception) must not swallow Ctrl-C into "internal error"."""
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    monkeypatch.setitem(runmod.GROUPS, 1, _crash(KeyboardInterrupt()))
    assert _main(lambda: _check(tmp_path, 1)) == 2
    err = capsys.readouterr().err
    assert "interrupted" in err and "internal error" not in err and "Traceback" not in err


def test_check_without_a_signal_leaves_the_handlers_as_they_were(tmp_path, monkeypatch, safety_handlers):
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    assert _check(tmp_path, 0) == 0
    assert {s: signal.getsignal(s) for s in STOP_SIGNALS} == safety_handlers["installed"]


# --- pre-phase-2 P5: a signal inside a suite's cleanup; an inherited SIG_IGN (nohup, background jobs) ---------------

def test_a_first_signal_inside_a_suites_cleanup_is_deferred(tmp_path, monkeypatch, capsys, safety_handlers):
    """The reviewer's probe_signal.py: the first SIGTERM arrives while the suite is already in its finally (dora stop
    after a normal end of the run). The suites' cleanup defers the stop signals (conflib.stop_signals.deferred), so the
    cleanup runs to its end; then the signal stops the run: exit 2, no report."""
    from conflib import stop_signals
    steps = []

    def l1(*a):
        try:
            steps.append("timeline done")
        finally:
            with stop_signals.deferred():
                steps.append("cleanup: dora stop begins")
                os.kill(os.getpid(), signal.SIGTERM)            # e.g. a tool timeout firing during dora stop
                for _ in range(50):
                    time.sleep(0.01)
                steps.append("cleanup: dora stop done")
                steps.append("cleanup: double closed")
        return [CheckResult("C1.x", 1, "r", "PASS", {})]
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    monkeypatch.setitem(runmod.GROUPS, 1, l1)
    rc = _main(lambda: _check(tmp_path, 1))
    assert steps == ["timeline done", "cleanup: dora stop begins", "cleanup: dora stop done", "cleanup: double closed"]
    assert rc == 2 and safety_handlers["hits"] == [] and not (tmp_path / "r.json").exists()
    assert "interrupted" in capsys.readouterr().err
    assert {s: signal.getsignal(s) for s in STOP_SIGNALS} == safety_handlers["installed"]


@pytest.mark.parametrize("ignored", [(signal.SIGHUP,), (signal.SIGINT,), (signal.SIGHUP, signal.SIGINT)])
def test_check_keeps_an_inherited_sig_ign(tmp_path, monkeypatch, safety_handlers, ignored):
    """The reviewer's probe_nohup.py: nohup leaves SIGHUP ignored, a non-interactive shell leaves a background job's
    SIGINT ignored. run.py installs its stop handler only on the other stop signals, so the closed terminal (SIGHUP)
    does not end the run; SIGTERM still does."""
    for s in ignored:
        signal.signal(s, signal.SIG_IGN)
    seen = {}

    def l0(*a):
        seen.update({s: signal.getsignal(s) for s in STOP_SIGNALS})
        for s in ignored:
            os.kill(os.getpid(), s)
        for _ in range(30):
            time.sleep(0.01)
        seen["survived"] = True
        return [CheckResult("static.x", 0, "L0", "PASS", "x")]
    monkeypatch.setitem(runmod.GROUPS, 0, l0)
    rc = _main(lambda: _check(tmp_path, 0))
    assert rc == 0 and seen.get("survived") and safety_handlers["hits"] == []
    for s in STOP_SIGNALS:
        if s in ignored:
            assert seen[s] == signal.SIG_IGN and signal.getsignal(s) == signal.SIG_IGN, s
        else:
            assert seen[s] not in (signal.SIG_IGN, safety_handlers["installed"][s]), s   # run.py's stop handler
            assert signal.getsignal(s) is safety_handlers["installed"][s]                 # restored


def test_selftest_keeps_an_inherited_sig_ign(tmp_path, monkeypatch, safety_handlers):
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    seen = []

    def fake(*a, **k):
        seen.append(signal.getsignal(signal.SIGHUP))
        os.kill(os.getpid(), signal.SIGHUP)
        for _ in range(30):
            time.sleep(0.01)
        return [CheckResult("selftest.good", 0, "c", "PASS", {})]
    monkeypatch.setattr(runmod, "run_selftest", fake)
    assert _main(lambda: _selftest(tmp_path)) == 0
    assert seen == [signal.SIG_IGN] and signal.getsignal(signal.SIGHUP) == signal.SIG_IGN
    assert safety_handlers["hits"] == []


def test_sigterm_still_interrupts_under_nohup(tmp_path, monkeypatch, capsys, safety_handlers):
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    seen, cleaned = [], []
    monkeypatch.setitem(runmod.GROUPS, 0, _l0_pass)
    monkeypatch.setitem(runmod.GROUPS, 1, _killed_group(signal.SIGTERM, seen, cleaned))
    assert _main(lambda: _check(tmp_path, 1)) == 2
    assert "no KeyboardInterrupt" not in seen and cleaned == [signal.SIGTERM] and safety_handlers["hits"] == []
    assert signal.getsignal(signal.SIGHUP) == signal.SIG_IGN
    assert "interrupted" in capsys.readouterr().err


def test_selftest_site_option(tmp_path, monkeypatch):
    """Task 0 of phase 2: --site picks the site (the Orin's garage_20261121 by default); it goes into the report."""
    seen = []
    monkeypatch.setattr(runmod, "run_selftest", lambda repo, work, progress=None, site=None:
                        seen.append(site) or [_st("guard")])
    assert _selftest(tmp_path, "--site", "garage_20261121_opt5") == 0
    assert seen == ["garage_20261121_opt5"]
    assert json.load(open(str(tmp_path / "w" / "selftest_report.json")))["meta"]["site"] == "garage_20261121_opt5"


def test_level1_checks_the_dataset_before_the_chassis_suite(tmp_path, monkeypatch):   # P2 minor 13 (nav modules P3)
    from profile_lib.layout import Layout
    fix = os.path.join(os.path.dirname(os.path.abspath(__file__)), "fixtures", "loc_noisy_pkg")
    monkeypatch.delenv("NAV_DATASETS", raising=False)
    called = []
    monkeypatch.setattr(runmod, "run_chassis", lambda *a: called.append(a) or [])
    with pytest.raises(EnvError) as e:
        runmod.run_level1(Layout(runmod.REPO, [fix], str(tmp_path / "ws")), "twod_noisy", "garage_20261121",
                          str(tmp_path / "w"))
    assert "is not there" in str(e.value) and "garage_tour.navrec" in str(e.value) and called == [], str(e.value)
