"""Selftest (design spec §8): evidence that the conformance checks can be trusted. Every case runs through the real
suites and must come out the way the table says.

Cases, in this order (ORDER), each a CheckResult selftest.<case> (level 0):
  guard              the Tracer case with chassis port can_usb (the robot's real link): chassis_suite.guard must
                     raise EnvError (pure: refused before any /sys read)
  guard_double_args  the Tracer case (chassis port vcan0) whose double runs with --iface can_usb: guard must raise
                     EnvError for the double's command line (pure, as guard)
  good               tools/conformance/selftest/minimal_tracer_driver.py, the reference driver: every C check PASS
                     (a SKIP is a FAIL: it declares every event), all groups C1-C11 present
  B1 .. B12          the same driver with env BAD=Bn, each breaking one contract rule: at least one check of its
                     SELFTEST group FAILs (other groups may fail too); B9 C7 (rc_override reason), B10 C10
                     (no_feedback), B11 C11 (after_estop) are the chassis-side rules a new driver most often gets wrong;
                     B12 C3 (cmd_capped_neg: a reverse command driven forward, within the caps)
  tracer_timeout_5s  the real tracer_dora_node with cmd_timeout_s 5.0: a C4 check FAILs, and the liveness witnesses
                     (LIVENESS) PASS -- the real node ran before and after the C4 window. Where the real node is not
                     built (a core-only build, BUILD_CHASSIS=OFF; plan R6) the reference driver
                     minimal_tracer_driver.py with the same cmd_timeout_s 5.0 stands in (STAND_IN; the case's report
                     and evidence say so), its log checked as the other cases'
  good_ackermann     the Ackermann reference kit (ACK_CASES: robots/ref_ackermann, a made-up test protocol on vcan0)
                     with tools/conformance/selftest/minimal_ackermann_driver.py: judged as good (every C check PASS,
                     C3 with C3.steer_capped and C3.no_turn_in_place)
  B16 .. B19         the Tracer driver again (added 2026-11-28 / 2026-11-29 with the checks they prove): B16 C1
                     (C1.restart_disarmed: restores its arm after a crash and restart), B17 C6
                     (C6.estop_malformed_*: ignores a malformed estop message), B18 C2 (C2.odom_format: odom in the
                     stack's own frames odom -> base_footprint), B19 C2 (C2.rc_flag: rc as a number, not a boolean)
  B13 .. B15         the Ackermann driver with env BAD=Bn: a C3 check FAILs -- B13 C3.steer_capped (no steer clamp),
                     B14 C3.cmd_capped_neg (no reverse cap at max_reverse), B15 C3.no_turn_in_place (v = 0, w != 0:
                     creeps forward)
  sim_robot_id       L2 with the sim bridge's robot_id changed to conf_wrong: S3.robot_id FAILs

A FAIL that rests only on an absence (chassis_checks: evidence["precondition"] = False -- the base did not move or
nothing was reported) is never a catch: a node that is not running fails the same way.

The L1 cases are case_from_profile(repo, <robot>, <site>) with the node block's path replaced by the case's minimal
driver (args, inputs, outputs unchanged; case_kit: tracer_mini and minimal_tracer_driver.py, or for ACK_CASES
ref_ackermann and minimal_ackermann_driver.py; every case on the one site run_selftest is given, default
garage_20261121: L1 does not drive on the map), named selftest-<case> (dataflow conf-selftest-<case>-chassis), each in
<work>/selftest/<case>/ (its L1 results in report.json there; run_case runs its dataflow and double in
<work>/selftest/<case>/l1, with no generated config next to them). The minimal driver logs to minimal_driver.jsonl next
to its config: a case whose driver did not start and exit cleanly in both runs (RUNS), ran another variant, failed or
lost CAN frames is a FAIL -- a crash must not pass for a caught violation. B7 must also have left run 2 by its Stop
path.

Any EnvError (vcan0, dora, leftovers, the Studio bridge...) ends the whole selftest (exit 2): a broken environment is
never reported as "the selftest caught it"."""
import dataclasses
import json
import os
import shutil

from conflib.chassis_checks import PRECONDITION
from conflib.chassis_suite import case_from_profile, guard, run_case
from conflib.kit import KitError
from conflib.report import CheckResult, EnvError, write_report
from conflib.sim_suite import run_sim
from conflib.static_checks import check_work_dir

HERE = os.path.dirname(os.path.abspath(__file__))
DRIVER_PATH = os.path.join(os.path.dirname(HERE), "selftest", "minimal_tracer_driver.py")
ACK_DRIVER_PATH = os.path.join(os.path.dirname(HERE), "selftest", "minimal_ackermann_driver.py")
DRIVER_LOG = "minimal_driver.jsonl"          # minimal_tracer_driver.LOG_NAME = minimal_ackermann_driver.LOG_NAME
ROBOT, SITE = "tracer_mini", "garage_20261121"
ACK_ROBOT = "ref_ackermann"                  # the Ackermann reference kit: a made-up test protocol, never a real car
REAL_PORT = "can_usb"                        # R29
WRONG_ROBOT_ID = "conf_wrong"
TIMEOUT_5S = 5.0
REAL_CASE = "tracer_timeout_5s"              # the case that runs the real driver when it is built
STAND_IN = "the real tracer_dora_node is not built here (BUILD_CHASSIS=OFF): the reference driver stands in"

# case -> the check groups (id prefix "C<n>.") of which at least one check must FAIL; good, good_ackermann: none,
# all PASS
SELFTEST = {"good": set(), "B1": {"C1"}, "B2": {"C4"}, "B3": {"C5"}, "B4": {"C6"}, "B5": {"C8"}, "B6": {"C2"},
            "B7": {"C9"}, "B8": {"C3"}, "B9": {"C7"}, "B10": {"C10"}, "B11": {"C11"}, "B12": {"C3"},
            "B16": {"C1"}, "B17": {"C6"}, "B18": {"C2"}, "B19": {"C2"},
            "tracer_timeout_5s": {"C4"},
            "good_ackermann": set(), "B13": {"C3"}, "B14": {"C3"}, "B15": {"C3"}}
GOODS = ("good", "good_ackermann")           # judged as good: every C check PASS, every group present
GOOD_NEEDS = {"good": ("C1.restart_disarmed", "C2.odom_format", "C2.rc_flag", "C6.estop_malformed_empty",
                       "C6.estop_malformed_not_json", "C6.estop_malformed_no_key", "C6.estop_malformed_not_bool"),
              "good_ackermann": ("C3.steer_capped", "C3.no_turn_in_place", "C1.restart_disarmed",
                                 "C6.estop_malformed_empty")}  # and these checks among them
ACK_CASES = ("good_ackermann", "B13", "B14", "B15")      # ACK_ROBOT with ACK_DRIVER_PATH (case_kit)
L1_CASES = ("good", "B1", "B2", "B3", "B4", "B5", "B6", "B7", "B8", "B9", "B10", "B11", "B12", "B16", "B17", "B18",
            "B19", "tracer_timeout_5s") + ACK_CASES
ORDER = ("guard", "guard_double_args") + L1_CASES + ("sim_robot_id",)     # 25 cases
C_GROUPS = tuple("C%d" % n for n in range(1, 12))
RUNS = 3                                     # chassis_suite.run_case: run 1 (C1-C8, C10, C11), run 2 (C9), run 3
                                             # (C1.restart_disarmed: killed once, restarted by dora)
# the driver log's start / exit records: runs 1 and 2 start and exit; run 3 starts, is killed (no exit), starts again
# and exits
DRIVER_SEQ = ["start", "exit", "start", "exit", "start", "start", "exit"]
# the real Tracer ran: at boot (C1), passing commands before the C4 window (C3.cmd_match), stopping after it (C5)
LIVENESS = {"tracer_timeout_5s": ("C1.boot_disarmed", "C3.cmd_match", "C5.disarm_stop")}

WHAT = {
    "guard": "the chassis case refuses the robot's real link (port can_usb)",
    "guard_double_args": "the chassis case refuses a double on the robot's real link (--iface can_usb)",
    "good": "the reference driver passes every C check",
    "B1": "boots armed (contract rule 1)",
    "B2": "never applies cmd_timeout_s (rule 2: command timeout)",
    "B3": "disarm / e-stop: silent at once, no zeros, no standby (rule 2)",
    "B4": "honours arm while the e-stop holds (rules 2, 6)",
    "B5": "ignores InputClosed (rule 4)",
    "B6": "state only every 1.0 s (output state: at least every 0.2 s)",
    "B7": "exits at once on Stop, no zeros, no standby (rule 5)",
    "B8": "no clamp to max_v / max_w (input cmd_vel)",
    "B9": "an rc takeover stops but reports reason disarm, not rc_override (rule 3)",
    "B10": "arm accepted without base feedback (input arm: refused when the base is not ready)",
    "B11": "armed before an e-stop: armed again by itself on the release (rule 6)",
    "B12": "drives forward on a reverse command, within the caps (input cmd_vel)",
    "tracer_timeout_5s": "the real Tracer driver with cmd_timeout_s 5.0 (rule 2: <= 0.5 s; not built: the reference "
                         "driver with the same setting)",
    "good_ackermann": "the Ackermann reference driver (ref_ackermann) passes every C check",
    "B13": "Ackermann: no clamp of the steering angle to max_steering_angle (input cmd_vel)",
    "B14": "Ackermann: reverse not capped at max_reverse (input cmd_vel)",
    "B15": "Ackermann: v = 0, w != 0 creeps forward at 0.05 m/s (no turning in place)",
    "B16": "restores its arm after a crash and restart (contract rule 1)",
    "B17": "ignores a malformed estop message (input estop: taken as an e-stop)",
    "B18": "odom in the stack's frames odom -> base_footprint (output odom)",
    "B19": "rc as a number 1 / 0, not a boolean (output state: rc optional, a boolean)",
    "sim_robot_id": "the sim bridge with a wrong robot_id (S3)",
}


def _clause(name):
    if name in ("guard", "guard_double_args", "sim_robot_id") + GOODS:
        return "selftest: " + WHAT[name]
    return "selftest: %s -- %s must FAIL" % (WHAT[name], ", ".join(sorted(SELFTEST[name])))


def _res(name, ok, evidence):
    return CheckResult("selftest." + name, 0, _clause(name), "PASS" if ok else "FAIL", evidence)


def _group(cid):
    return cid.split(".", 1)[0]


def _unmet(r):
    """An absence-only FAIL (chassis_checks PRECONDITION marker)."""
    return isinstance(r.evidence, dict) and r.evidence.get(PRECONDITION) is False


def selftest_verdict(case_name, results, driver_problem=None):
    """selftest.<case_name> from that case's L1 results (R28). good, good_ackermann (GOODS): every result PASS and every
    group C1-C11 present, good_ackermann also C3.steer_capped and C3.no_turn_in_place (GOOD_NEEDS); Bn /
    tracer_timeout_5s: every SELFTEST group has a FAIL among the results whose id starts
    with "<group>." that is not absence-only (PRECONDITION marker), and every LIVENESS witness of the case PASSes.
    driver_problem (driver_problem()): the minimal driver did not run as intended -> FAIL whatever the results."""
    if case_name not in SELFTEST:
        raise ValueError("no selftest case %r (cases: %s)" % (case_name, ", ".join(SELFTEST)))
    if case_name in GOODS:
        non_pass = ["%s=%s" % (r.id, r.result) for r in results if r.result != "PASS"]
        missing = [g for g in C_GROUPS if not any(_group(r.id) == g for r in results)]
        ev = {"non_pass": non_pass, "missing_groups": missing, "n_checks": len(results)}
        ok = not non_pass and not missing
        if case_name in GOOD_NEEDS:
            ev["missing_checks"] = [c for c in GOOD_NEEDS[case_name] if not any(r.id == c for r in results)]
            ok = ok and not ev["missing_checks"]
    else:
        targets = sorted(SELFTEST[case_name])
        hits = [r for r in results if r.result == "FAIL" and any(r.id.startswith(g + ".") for g in targets)]
        caught = [r.id for r in hits if not _unmet(r)]
        ev = {"target": targets, "caught_by": caught, "precondition_fails": [r.id for r in hits if _unmet(r)],
              "failing": [r.id for r in results if r.result == "FAIL"]}
        ok = all(any(c.startswith(g + ".") for c in caught) for g in targets)
        witnesses = LIVENESS.get(case_name, ())
        if witnesses:
            got = {r.id: r.result for r in results}
            ev["liveness"] = {w: got.get(w, "absent") for w in witnesses}
            dead = ["%s=%s" % (w, got.get(w, "absent")) for w in witnesses if got.get(w) != "PASS"]
            if dead:
                ev["why"] = "real Tracer did not run (liveness witnesses not PASS: %s)" % ", ".join(dead)
                ok = False
    if driver_problem:
        ev["driver"] = driver_problem
        ok = False
    return _res(case_name, ok, ev)


def _write_json(path, obj):
    with open(path, "w") as f:
        json.dump(obj, f, indent=2, sort_keys=True)
        f.write("\n")


def _read_jsonl(path):
    out = []
    with open(path) as f:
        for line in f:
            try:
                d = json.loads(line)
            except ValueError:
                continue
            if isinstance(d, dict):
                out.append(d)
    return out


def driver_problem(log_path, bad):
    """None when the minimal driver's log shows exactly RUNS clean runs of variant bad (None = the reference driver):
    DRIVER_SEQ (run 3: killed, started again by dora as a new process), every start with that BAD, no error, no failed
    CAN send, and for B7 run 2 (C9) left by the Stop path (why "stop", no stop frames). Otherwise why not."""
    try:
        recs = _read_jsonl(log_path)
    except OSError:
        recs = []
    starts = [r for r in recs if r.get("kind") == "start"]
    if not starts:
        return "the minimal driver never started (no start record in %s)" % log_path
    ran = sorted({str(r.get("bad")) for r in starts if (r.get("bad") or None) != (bad or None)})
    if ran:
        return "the minimal driver ran with BAD=%s, not BAD=%s (%s)" % ("/".join(ran), bad, log_path)
    errors = [r for r in recs if r.get("kind") == "error"]
    if errors:
        return "the minimal driver failed: %s (%s)" % (str(errors[0].get("error"))[:200], log_path)
    exits = [r for r in recs if r.get("kind") == "exit"]
    seq = [r["kind"] for r in recs if r.get("kind") in ("start", "exit")]
    if seq != DRIVER_SEQ:
        return ("the minimal driver started %d times and exited cleanly %d times (%s); each case needs %d runs: %s "
                "(crashed, killed out of turn or never started; %s)"
                % (len(starts), len(exits), " ".join(seq), RUNS, " ".join(DRIVER_SEQ), log_path))
    if starts[2].get("pid") == starts[3].get("pid"):
        return "run 3: the minimal driver was not restarted as a new process (pid %s; %s)" % (starts[2].get("pid"),
                                                                                             log_path)
    failed = sum(r.get("send_failed") or 0 for r in exits if isinstance(r.get("send_failed"), int))
    if failed:
        return "the minimal driver could not send %d CAN frames (%s)" % (failed, log_path)
    if bad == "B7":
        last = exits[1]                # run 2's
        if last.get("why") != "stop" or last.get("stop_frames") != 0:
            return ("B7 did not leave run 2 by its Stop path (why %r, stop_frames %r; want 'stop', 0; %s)"
                    % (last.get("why"), last.get("stop_frames"), log_path))
    return None


def _profile_case(repo, work, site=SITE, robot=ROBOT):
    """The robot's L1 case (the Tracer's unless told otherwise); a broken profile or driver description is an EnvError
    here: the selftest tests the checks, not the profile (L0 does)."""
    from profile_lib.schema import ProfileError
    try:
        return case_from_profile(repo, robot, site, work)
    except (KitError, ProfileError, ValueError, OSError) as e:
        raise EnvError("cannot build the chassis case from %s / %s: %s: %s" % (robot, site, type(e).__name__, e))


def case_kit(name):
    """(robot, minimal driver) of an L1 selftest case: ref_ackermann and minimal_ackermann_driver.py for ACK_CASES,
    tracer_mini and minimal_tracer_driver.py for the others (tracer_timeout_5s keeps the real tracer_dora_node when it is
    built, real_driver_built)."""
    if name not in L1_CASES:
        raise ValueError("no L1 selftest case %r" % name)
    return (ACK_ROBOT, ACK_DRIVER_PATH) if name in ACK_CASES else (ROBOT, DRIVER_PATH)


def real_driver_built(node_block):
    """Whether the node block's program exists (an absolute path, or a command on PATH), as run_case requires."""
    p = node_block["path"]
    return os.path.isfile(p) if os.path.isabs(p) else shutil.which(p) is not None


def selftest_case(repo, name, work, site=SITE):
    """The ChassisCase of an L1 selftest case (R27), its config in <work>/chassis_test.json. tracer_timeout_5s: the
    real driver when it is built, else the reference driver (STAND_IN), both with cmd_timeout_s 5.0."""
    robot, driver = case_kit(name)
    case = _profile_case(repo, work, site, robot)
    case = dataclasses.replace(case, name="selftest-" + name)
    if name == REAL_CASE:
        cfg = dict(case.chassis_cfg, cmd_timeout_s=TIMEOUT_5S)
        _write_json(case.node_block["args"], cfg)
        case = dataclasses.replace(case, chassis_cfg=cfg)
        if real_driver_built(case.node_block):
            return case
        node = dict(case.node_block, path=driver)
        node.pop("env", None)
        return dataclasses.replace(case, node_block=node)
    node = dict(case.node_block, path=driver)
    node.pop("env", None)
    if name not in GOODS:
        node["env"] = {"BAD": name}
    return dataclasses.replace(case, node_block=node)


def guard_result(repo, work, site=SITE):
    """selftest.guard (R29): the Tracer case with chassis port can_usb -> guard raises EnvError."""
    try:
        case = _profile_case(repo, os.path.join(str(work), "selftest", "guard"), site)
    except EnvError as e:
        raise EnvError("selftest guard: %s" % e)
    case = dataclasses.replace(case, name="selftest-guard", chassis_cfg=dict(case.chassis_cfg, port=REAL_PORT))
    want = "has port: %r" % REAL_PORT          # chassis_suite.guard's real-link refusal names the key and the value
    try:
        guard(case)
    except EnvError as e:
        msg = str(e)
        if want in msg and "real link" in msg:
            return _res("guard", True, {"port": REAL_PORT, "real_link": case.real_link, "refused": msg})
        return _res("guard", False, {"port": REAL_PORT, "real_link": case.real_link, "refused": msg,
                                     "why": "guard refused, but not for the real link (want %r)" % want})
    return _res("guard", False, {"port": REAL_PORT, "real_link": case.real_link,
                                 "why": "guard accepted a chassis config carrying the robot's real link"})


def guard_double_args_result(repo, work, site=SITE):
    """selftest.guard_double_args (final review F1): the Tracer case whose double runs with --iface can_usb (its
    chassis config still on vcan0) -> guard raises EnvError for the double's command line."""
    try:
        case = _profile_case(repo, os.path.join(str(work), "selftest", "guard_double_args"), site)
    except EnvError as e:
        raise EnvError("selftest guard_double_args: %s" % e)
    args = ["--iface", REAL_PORT]
    case = dataclasses.replace(case, name="selftest-guard_double_args", double=dict(case.double, args=args))
    ev = {"double_args": args, "chassis_port": case.chassis_cfg.get("port"), "real_link": case.real_link}
    try:
        guard(case)
    except EnvError as e:
        msg = str(e)
        if REAL_PORT in msg and "double" in msg and "real link" in msg:
            return _res("guard_double_args", True, dict(ev, refused=msg))
        return _res("guard_double_args", False, dict(ev, refused=msg, why="guard refused, but not for the double's "
                                                                          "real-link argument"))
    return _res("guard_double_args", False, dict(ev, why="guard accepted a double running on the robot's real link"))


def wrong_robot_id(bridge_cfg):
    """R30's mutation: the sim bridge config with robot_id conf_wrong (a copy)."""
    return dict(bridge_cfg, robot_id=WRONG_ROBOT_ID)


def sim_verdict(results):
    """selftest.sim_robot_id: PASS iff S3.robot_id is among the results and FAILs."""
    s3 = [r for r in results if r.id == "S3.robot_id"]
    ok = bool(s3) and all(r.result == "FAIL" for r in s3)
    return _res("sim_robot_id", ok, {"robot_id": WRONG_ROBOT_ID,
                                     "S3.robot_id": s3[0].result if s3 else "absent",
                                     "results": ["%s=%s" % (r.id, r.result) for r in results]})


_LINE_KEYS = ("caught_by", "precondition_fails", "non_pass", "missing_groups", "driver", "why", "S3.robot_id",
              "refused", "double_args")


def _line(r):
    ev = r.evidence
    if isinstance(ev, dict):
        ev = {k: v for k, v in ev.items() if k in _LINE_KEYS}
    s = " ".join(json.dumps(ev, ensure_ascii=False, default=str).split())
    return "%s %s — %s" % (r.result, r.id, s if len(s) <= 160 else s[:157] + "...")


def print_progress(r):
    print(_line(r), flush=True)


def _l1(repo, name, work, site=SITE):
    cwork = os.path.join(work, "selftest", name)
    log = os.path.join(cwork, DRIVER_LOG)
    try:
        os.makedirs(cwork, exist_ok=True)
        if os.path.lexists(log):
            os.remove(log)
        case = selftest_case(repo, name, cwork, site)
        results = run_case(case, cwork)
    except EnvError as e:
        raise EnvError("selftest %s: %s" % (name, e))
    except OSError as e:
        raise EnvError("selftest %s: %s" % (name, e))
    stand_in = name == REAL_CASE and case.node_block["path"] == DRIVER_PATH
    meta = {"selftest_case": name, "dataflow": "conf-%s-chassis" % case.name, "node": case.node_block}
    if stand_in:
        meta["stand_in"] = STAND_IN
    write_report(os.path.join(cwork, "report.json"), meta, results)
    problem = None
    if name != REAL_CASE or stand_in:
        problem = driver_problem(log, None if name in GOODS or name == REAL_CASE else name)
    v = selftest_verdict(name, results, driver_problem=problem)
    if stand_in:
        v.evidence["stand_in"] = STAND_IN
    return v


def run_selftest(repo, work, progress=print_progress, site=SITE):
    """[selftest.<case> for case in ORDER] (level 0); progress(result) as each case ends. site: the site for every case,
    the Ackermann L1 cases too (default garage_20261121; its map paths must exist here, so another machine passes its
    own). EnvError from any case propagates (exit 2), naming the case."""
    repo, work = os.path.abspath(str(repo)), os.path.abspath(str(work))
    check_work_dir(repo, work)
    progress = progress or (lambda r: None)
    results = []

    def done(r):
        results.append(r)
        progress(r)

    done(guard_result(repo, work, site=site))
    done(guard_double_args_result(repo, work, site=site))
    for name in L1_CASES:
        done(_l1(repo, name, work, site=site))
    swork = os.path.join(work, "selftest", "sim_robot_id")
    try:
        sim = run_sim(repo, ROBOT, site, swork, mutate_bridge=wrong_robot_id)
    except EnvError as e:
        raise EnvError("selftest sim_robot_id: %s" % e)
    done(sim_verdict(sim))
    return results
