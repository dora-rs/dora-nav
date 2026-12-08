#!/usr/bin/env python3
"""run.py check --robot R --site S --level N [--work DIR] [--report FILE] [--repo DIR]
   run.py selftest [--work DIR] [--report FILE] [--repo DIR]
   run.py live STEP [--work DIR] [--port 9998] ...   (L4 on the real robot; conflib/live.py; run.py live --help)
   run.py scenario FILE [--seeds N] [--ideal] [--no-self-filter] [--no-start-escape] [--no-carrot-extend] [--no-feedback-tracking] [--no-final-approach] [--require K] [--work DIR] [--repo DIR]
                   [--robot R] [--site S] [--package P --workspace W]

check exit status: 0 the requested level was reached; 1 a FAIL, or the level was not reached; 2 usage or environment
error (one line on stderr).
selftest (conflib/selftest.py; needs vcan0, dora and the Studio bridge, and uses the built tracer_dora_node if there
is one -- else the reference driver stands in for tracer_timeout_5s; about 15 min):
one line per case as it ends, the report in <work>/selftest_report.json ("level": null: no conformance level); exit 0
every selftest.* PASS, 1 otherwise, 2 usage or environment error (no report).
live: one checklist step per call (preflight, arm, goal, disarm, estop, release, report), each only after the user's
go; exit 0 PASS, 1 FAIL, 2 refused (nothing sent), an environment error or an internal error. A 2 can come after a
command went out (conflib/live.py, "Exit 2"): after a goal went out, an internal error exits 2 only once the backstop
has sent the one disarm and recorded L4.goal FAIL.
scenario (conflib/scenario_suite.py; needs dora and the built sim stack, no Studio bridge): one goal from a start pose,
N runs on the sim with the scenario's seeded sim2d realism (--ideal: without it), one line per run as it ends, the
totals, <work>/scenario_report.json and summary.txt. Not a conformance level. Exit 0 at least --require runs (default:
every run) SUCCEEDED, 1 fewer, 2 usage or environment error. --robot / --site replace the file's (the same robot and
site under a robot package's names; the site must have the scenario's goal ids); --package / --workspace as for check
(the package's manifest checked first; default work <workspace>/conformance/scenario_<name>...).
Every command: an internal error (a bug in the tool, an unexpected OSError...) prints "internal error (not a
verdict): <type>: <message>" and the traceback on stderr and exits 2, never 1 (1 is a verdict: FAIL).
check / selftest: Ctrl-C, SIGTERM and SIGHUP raise KeyboardInterrupt (the first one counts, later ones are ignored
until the run is over, as live goal does), so the suites' cleanups (finally: dora stop, the double's end) run; then
one line "interrupted ... not a verdict" on stderr, no report, exit 2. A suite's cleanup runs with the three deferred
(conflib/stop_signals.py): a stop signal arriving while it runs is only recorded, so it cannot cut the cleanup short;
once the cleanup is over it stops the run as above (only the few bytecodes at the top of a finally, before the
switch, are not covered). A stop signal already ignored when run.py starts (nohup's
SIGHUP, a background job's SIGINT) stays ignored. The previous handlers are restored afterwards."""
import argparse
import os
import signal
import sys
import time
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "profile"))

from conflib.chassis_suite import run_chassis  # noqa: E402
from conflib.kit import KitError, load_kit  # noqa: E402
from conflib.live import _STOP_SIGNALS, _quiet, _set_handler, _stop_handler  # noqa: E402
from conflib.live import add_parser as add_live_parser  # noqa: E402
from conflib.report import (EnvError, apply_exceptions, level_reached, package_provenance,  # noqa: E402
                            packages_provenance, provenance, summary, write_report)
from conflib.selftest import SITE as SELFTEST_SITE  # noqa: E402
from conflib.selftest import print_progress, run_selftest  # noqa: E402
from conflib.sim_suite import run_sim  # noqa: E402
from conflib.static_checks import check_work_dir, run_static  # noqa: E402

REPO = os.path.dirname(os.path.dirname(HERE))


# level -> test group, a function (repo, robot, site, work) -> [CheckResult]; None: not implemented yet. L1 needs
# vcan0 and dora, L2 dora and the Studio bridge build ($STUDIO_BRIDGE_DIR) with TCP 7452 and UDP 19997 free
# (chassis_suite / sim_suite: environment problems are EnvError, exit 2).
def run_level1(repo, robot, site, work):
    """L1: the chassis contract on the double (chassis_suite), then L1-loc when the localization module has replay:
    (loc_suite; nav modules P2). A missing dataset is found before the chassis suite runs (check_dataset; nav modules
    P3)."""
    from conflib.loc_suite import check_dataset, run_loc
    check_dataset(repo, robot, site)
    return run_chassis(repo, robot, site, work) + run_loc(repo, robot, site, work)


GROUPS = {
    0: run_static,
    1: run_level1,
    2: run_sim,
}
LEVEL_CHOICES = (0, 1, 2, 4)
# Ctrl-C / SIGTERM / SIGHUP end them through their finally blocks, exit 2
INTERRUPTIBLE = ("check", "selftest", "scenario")


def layout_of(args):
    """The tree (--repo), and the robot package and workspace when given (tools/profile/profile_lib/layout.py)."""
    from profile_lib.layout import Layout
    from profile_lib.schema import ProfileError
    try:
        layout = Layout(os.path.abspath(args.repo), getattr(args, "package", None), getattr(args, "workspace", None))
    except ProfileError as e:
        raise EnvError(str(e))
    for w in layout.warnings:          # the package manifest's (no compatibility range declared...)
        print("run.py: warning: %s" % w, file=sys.stderr)
    return layout


def cmd_check(args):
    repo = layout_of(args)
    base = os.path.join(repo.workspace, "conformance") if repo.workspace else \
        os.path.join(os.environ.get("TMPDIR") or "/tmp", "conformance")
    work = args.work or os.path.join(base, args.robot)
    if not os.path.isdir(os.path.join(repo, "robots")):
        raise EnvError("--repo %s: no robots/ directory, not a DORA_NAV tree" % repo)
    check_work_dir(repo, work)
    if args.level == 4:
        raise EnvError("level 4: not implemented yet (use the live subcommand)")
    for lv in sorted(GROUPS):          # fail early, before anything runs
        if lv <= args.level and GROUPS[lv] is None:
            raise EnvError("level %d: not implemented yet" % lv)
    try:
        os.makedirs(work, exist_ok=True)
    except OSError as e:
        raise EnvError("cannot create the work directory %s: %s" % (work, e.strerror or e))
    results = []
    for lv in sorted(GROUPS):
        if lv <= args.level:
            results += GROUPS[lv](repo, args.robot, args.site, work)
    try:
        exceptions = load_kit(repo, args.robot)["exceptions"]
    except KitError:
        exceptions = []                # static.kit already reports it
    results = apply_exceptions(results, exceptions)
    print(summary(results))
    meta = {"robot": args.robot, "site": args.site, "requested_level": args.level, "repo": repo.core,
            "exceptions": exceptions, "time": time.time(), "provenance": provenance(repo.core)}
    if repo.package:                   # each package's version (git head, uncommitted paths) and what it requires
        meta.update(package=repo.package, packages=list(repo.packages), workspace=repo.workspace,
                    package_provenance=package_provenance(repo), packages_provenance=packages_provenance(repo),
                    package_warnings=list(repo.warnings))
    report = args.report or os.path.join(work, "report.json")
    try:
        os.makedirs(os.path.dirname(os.path.abspath(report)), exist_ok=True)
        write_report(report, meta, results)
    except OSError as e:
        raise EnvError("cannot write the report %s: %s" % (report, e.strerror or e))
    reached = level_reached(results)
    ok = reached is not None and reached >= args.level and not any(r.result == "FAIL" for r in results)
    return 0 if ok else 1


def cmd_selftest(args):
    repo = os.path.abspath(args.repo)
    work = os.path.abspath(args.work or os.path.join(os.environ.get("TMPDIR") or "/tmp", "conformance", "selftest"))
    if not os.path.isdir(os.path.join(repo, "robots")):
        raise EnvError("--repo %s: no robots/ directory, not a DORA_NAV tree" % repo)
    check_work_dir(repo, work)
    try:
        os.makedirs(work, exist_ok=True)
    except OSError as e:
        raise EnvError("cannot create the work directory %s: %s" % (work, e.strerror or e))
    results = run_selftest(repo, work, progress=print_progress, site=args.site)
    n_pass = sum(1 for r in results if r.result == "PASS")
    print("selftest: %d/%d PASS" % (n_pass, len(results)))
    report = args.report or os.path.join(work, "selftest_report.json")
    try:
        os.makedirs(os.path.dirname(os.path.abspath(report)), exist_ok=True)
        write_report(report, {"kind": "selftest", "repo": repo, "work": work, "site": args.site, "time": time.time(),
                              "provenance": provenance(repo)}, results, level=None)
    except OSError as e:
        raise EnvError("cannot write the report %s: %s" % (report, e.strerror or e))
    return 0 if results and n_pass == len(results) else 1


def cmd_scenario(args):
    from conflib.scenario_suite import load_scenario, main_progress, override, run_scenario
    if not os.path.isdir(os.path.join(os.path.abspath(args.repo), "robots")):
        raise EnvError("--repo %s: no robots/ directory, not a DORA_NAV tree" % os.path.abspath(args.repo))
    sc = override(load_scenario(args.file), args.robot, args.site)
    repo = layout_of(args)             # the manifest is checked here, before the run renders anything
    if args.seeds is not None and args.seeds < 1:
        raise EnvError("--seeds: expected >= 1, got %d" % args.seeds)
    base = os.path.join(repo.workspace, "conformance") if repo.workspace else \
        os.path.join(os.environ.get("TMPDIR") or "/tmp", "conformance")
    work = os.path.abspath(args.work or os.path.join(base, "scenario_" + sc["scenario"]
                                                     + ("_ideal" if args.ideal else "")
                                                     + ("_noself" if args.no_self_filter else "")
                                                     + ("_noescape" if args.no_start_escape else "")
                                                     + ("_noextend" if args.no_carrot_extend else "")
                                                     + ("_nofeedback" if args.no_feedback_tracking else "")
                                                     + ("_noapproach" if args.no_final_approach else "")))
    report = run_scenario(repo, args.file, work, seeds=args.seeds, ideal=args.ideal,
                          no_self_filter=args.no_self_filter, no_start_escape=args.no_start_escape,
                          progress=main_progress, no_carrot_extend=args.no_carrot_extend, robot=args.robot,
                          site=args.site, no_feedback_tracking=args.no_feedback_tracking,
                          no_final_approach=args.no_final_approach)
    t = report["totals"]
    need = t["runs"] if args.require is None else args.require
    print("scenario %s: %d/%d SUCCEEDED (required %d); report %s"
          % (sc["scenario"], t["succeeded"], t["runs"], need, os.path.join(work, "scenario_report.json")))
    return 0 if t["succeeded"] >= need else 1


def main(argv=None):
    ap = argparse.ArgumentParser(prog="run.py", description="Robot-kit conformance runner.")
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("check", help="L0 static / L1 chassis / L2 sim checks up to --level")
    c.add_argument("--robot", required=True)
    c.add_argument("--site", required=True)
    c.add_argument("--level", type=int, required=True, choices=LEVEL_CHOICES)
    c.add_argument("--work", help="work directory (default: $TMPDIR/conformance/<robot>)")
    c.add_argument("--report", help="report file (default: <work>/report.json)")
    c.add_argument("--repo", default=REPO, help="repository root (default: %(default)s)")
    c.add_argument("--package", action="append", help="robot package outside the tree holding --robot / --site / its drivers "
                   "(docs/INTEGRATION.md); needs --workspace; repeat it to use several (searched in the order given)")
    c.add_argument("--workspace", help="where renders and the work directory go (default work: "
                   "<WORKSPACE>/conformance/<robot>); the tree is only read")
    c.set_defaults(fn=cmd_check)
    s = sub.add_parser("selftest", help="the checks' own test: two guard cases, the Tracer reference driver and twelve "
                       "bad drivers, the Tracer with a 5 s timeout, the Ackermann reference driver (ref_ackermann) and "
                       "three bad drivers, a wrong sim robot_id (21 cases, about 15 min)")
    s.add_argument("--site", default=SELFTEST_SITE, help="the site for every case (the Ackermann L1 cases too); its "
                   "map paths must exist on this machine (default: %(default)s, the Orin's)")
    s.add_argument("--work", help="work directory (default: $TMPDIR/conformance/selftest)")
    s.add_argument("--report", help="report file (default: <work>/selftest_report.json)")
    s.add_argument("--repo", default=REPO, help="repository root (default: %(default)s)")
    s.set_defaults(fn=cmd_selftest)
    sc = sub.add_parser("scenario", help="one goal from a start pose over N seeded runs on the realistic sim "
                        "(tools/conformance/scenarios/*.yaml; not a conformance level)")
    sc.add_argument("file", help="the scenario file, e.g. tools/conformance/scenarios/hunter_uturn.yaml")
    sc.add_argument("--seeds", type=int, help="runs (default: the scenario's seeds); run k uses pose_error seed k")
    sc.add_argument("--ideal", action="store_true", help="without the scenario's sim2d realism (the ideal L2 sim)")
    sc.add_argument("--no-self-filter", action="store_true", help="without the profile's scan self-filter "
                    "(obstacles.self_filter_margin; sim2d's scan and the controller): the body points (sim2d "
                    "self_points) reach the controller, as on the car before the filter")
    sc.add_argument("--no-start-escape", action="store_true", help="without the Hybrid-A* start escape "
                    "(hybrid_astar.json start_escape_m 0): a start in the planning margin is start_in_lethal, as "
                    "before 2026-11-30")
    sc.add_argument("--no-carrot-extend", action="store_true", help="without the controller's carrot past a "
                    "segment's end (pure_pursuit.json carrot_extend false): the carrot stops at a cusp / the goal, as "
                    "before 2026-11-30")
    sc.add_argument("--no-feedback-tracking", action="store_true", help="without the controller's rear-wheel "
                    "feedback tracking (pure_pursuit.json feedback_tracking false): it steers by the carrot, as before "
                    "2026-12-01")
    sc.add_argument("--no-final-approach", action="store_true", help="without the Hybrid-A* final approach "
                    "(hybrid_astar.json final_approach_m 0): no staging pose, as before 2026-12-01")
    sc.add_argument("--require", type=int, help="exit 0 when at least this many runs SUCCEEDED (default: all)")
    sc.add_argument("--work", help="work directory (default: $TMPDIR/conformance/scenario_<name>[_ideal])")
    sc.add_argument("--repo", default=REPO, help="repository root (default: %(default)s)")
    sc.add_argument("--robot", help="instead of the scenario file's robot (e.g. the same robot in a package)")
    sc.add_argument("--site", help="instead of the scenario file's site; it must have the scenario's goal ids")
    sc.add_argument("--package", help="robot package outside the tree holding --robot / --site / its drivers "
                    "(docs/INTEGRATION.md); needs --workspace")
    sc.add_argument("--workspace", help="where the render and the work directory go (default work: "
                    "<WORKSPACE>/conformance/scenario_<name>...); the tree is only read")
    sc.set_defaults(fn=cmd_scenario)
    add_live_parser(sub, REPO)
    args = ap.parse_args(argv)
    saved = []
    if args.cmd in INTERRUPTIBLE:      # a tool timeout or a closed terminal must not skip the cleanup (dora stop...)
        saved = [(sig, signal.getsignal(sig)) for sig in _STOP_SIGNALS]
        for sig, h in saved:
            if h != signal.SIG_IGN:    # P5 (b): an inherited SIG_IGN stays (nohup's SIGHUP, a background job's SIGINT)
                _set_handler(sig, _stop_handler)
    try:
        return args.fn(args)
    except EnvError as e:
        print("run.py: %s" % e, file=sys.stderr)
        return 2
    except Exception as e:   # noqa: BLE001  (a crash is no verdict: never exit 1, which means FAIL)
        print("run.py: internal error (not a verdict): %s: %s" % (type(e).__name__, e), file=sys.stderr)
        traceback.print_exc()
        return 2
    except KeyboardInterrupt:          # not an Exception: never reported as an internal error
        if args.cmd not in INTERRUPTIBLE:
            raise                      # live handles its own (cmd_live)
        _quiet()
        print("run.py: %s interrupted (Ctrl-C, SIGTERM or SIGHUP) after its cleanup ran: not a verdict, no report"
              % args.cmd, file=sys.stderr)
        return 2
    finally:
        for sig, h in saved:
            _set_handler(sig, h)


if __name__ == "__main__":
    sys.exit(main())
