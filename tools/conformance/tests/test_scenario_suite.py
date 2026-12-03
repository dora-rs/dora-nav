"""conflib/scenario_suite.py: the scenario file, the pure analysis, the dataflow, run.py scenario's exit codes."""
import math
import os

import pytest

import run
from conflib import scenario_suite as ss
from conflib.report import EnvError

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
UTURN = os.path.join(REPO, "tools", "conformance", "scenarios", "hunter_uturn.yaml")


def write(tmp_path, text):
    p = tmp_path / "sc.yaml"
    p.write_text(text)
    return str(p)


BASE = ("scenario: t\nrobot: hunter_se\nsite: area_3p2x4p6_20261127\ngoal: D\nstart: null\nseeds: 2\n"
        "wait: {base_s: 30, per_m_s: 8, per_cusp_s: 4, cap_s: 180, no_path_s: 15}\n")


def test_uturn_scenario_loads():
    sc = ss.load_scenario(UTURN)
    assert (sc["robot"], sc["site"], sc["goal"], sc["seeds"], sc["start"]) == \
        ("hunter_se", "area_3p2x4p6_20261127", "D", 8, None)
    assert sc["sim2d"]["actuator"] == {"latency_s": 0.1, "start_delay_s": 0.5, "accel": 0.5, "decel": 0.8,
                                       "steer_rate": 0.4, "steer_zero_at_stop": True, "v_gain": 0.9}
    assert sc["sim2d"]["pose_error"] == {"white_xy": 0.008, "white_yaw": 0.004, "drift_xy": 0.025,
                                         "drift_yaw": 0.01, "tau_s": 1.0}
    assert sc["wait"]["cap_s"] == 180
    sp = sc["sim2d"]["self_points"]          # the car's rear edge in its scan (2026-11-29)
    assert sp["dropout"] == 0.7 and len(sp["points"]) == 9


def test_c_from_b_scenario_loads():
    sc = ss.load_scenario(os.path.join(REPO, "tools", "conformance", "scenarios", "hunter_c_from_b.yaml"))
    assert (sc["goal"], sc["start"]) == ("C", {"x": 2.39, "y": 0.83, "yaw_deg": 2.9})
    assert sc["sim2d"] == ss.load_scenario(UTURN)["sim2d"]


def test_start_escape_scenarios_load():
    sc = os.path.join(REPO, "tools", "conformance", "scenarios")
    b = ss.load_scenario(os.path.join(sc, "hunter_b_from_c.yaml"))
    assert (b["goals"], b["start"]) == (["B"], {"x": 1.233, "y": 0.312, "yaw_deg": 99.3})
    w = ss.load_scenario(os.path.join(sc, "hunter_b_near_wall.yaml"))
    assert (w["goals"], w["start"]) == (["B"], {"x": 2.05, "y": 0.86, "yaw_deg": 25.0})
    s = ss.load_scenario(os.path.join(sc, "hunter_session_dcb.yaml"))
    assert (s["goal"], s["goals"], s["start"]) == (["D", "C", "B"], ["D", "C", "B"], None)
    for x in (b, w, s):
        assert x["sim2d"] == ss.load_scenario(UTURN)["sim2d"]


def test_strip_start_escape(tmp_path):
    import json
    fp = [[0.77, 0.42], [0.77, -0.42], [-0.25, -0.42], [-0.25, 0.42]]
    (tmp_path / "hybrid_astar.json").write_text(json.dumps({"start_escape_footprint": fp, "start_escape_m": 1.0}))
    assert ss.strip_start_escape(str(tmp_path)) is True
    assert json.loads((tmp_path / "hybrid_astar.json").read_text())["start_escape_m"] == 0.0
    assert ss.strip_start_escape(str(tmp_path)) is False            # off already
    (tmp_path / "hybrid_astar.json").write_text(json.dumps({"start_escape_footprint": [], "start_escape_m": 1.0}))
    assert ss.strip_start_escape(str(tmp_path)) is False            # never on
    assert ss.strip_start_escape(str(tmp_path / "none")) is False   # no Hybrid-A* (a differential robot)


def test_near_goal_scenario_start_list(tmp_path):
    sc = ss.load_scenario(os.path.join(REPO, "tools", "conformance", "scenarios", "hunter_near_goal.yaml"))
    assert sc["goals"] == ["C"] and len(sc["start"]) == 4
    assert sc["sim2d"] == ss.load_scenario(UTURN)["sim2d"]
    assert [ss.run_start(sc, k)["x"] for k in range(1, 9)] == [1.346, 1.45, 0.914, 1.5] * 2   # run k: start[(k-1) % 4]
    one = ss.load_scenario(UTURN)
    assert ss.run_start(one, 3) is None                                                     # the site's start_pose
    for bad in ("start: []\n", "start: [{x: 1}]\n", "start: [{x: 1, y: 2, z: 3}]\n", "start: [5]\n"):
        doc = open(UTURN).read().replace("start: null", bad.strip())
        with pytest.raises(EnvError, match="start"):
            ss.load_scenario(write(tmp_path, doc))


def test_strip_carrot_extend(tmp_path):
    import json
    (tmp_path / "pure_pursuit.json").write_text(json.dumps({"carrot_extend": True, "allow_reversing": True}))
    assert ss.strip_carrot_extend(str(tmp_path)) is True
    assert json.loads((tmp_path / "pure_pursuit.json").read_text())["carrot_extend"] is False
    assert ss.strip_carrot_extend(str(tmp_path)) is False            # off already
    (tmp_path / "pure_pursuit.json").write_text(json.dumps({"allow_reversing": False}))
    assert ss.strip_carrot_extend(str(tmp_path)) is False            # never on (a differential robot)
    assert ss.strip_carrot_extend(str(tmp_path / "none")) is False


def test_strip_feedback_tracking_and_final_approach(tmp_path):
    import json
    (tmp_path / "pure_pursuit.json").write_text(json.dumps({"feedback_tracking": True, "allow_reversing": True}))
    (tmp_path / "hybrid_astar.json").write_text(json.dumps({"final_approach_m": 0.8}))
    assert ss.strip_feedback_tracking(str(tmp_path)) is True
    assert json.loads((tmp_path / "pure_pursuit.json").read_text())["feedback_tracking"] is False
    assert ss.strip_feedback_tracking(str(tmp_path)) is False         # off already
    assert ss.strip_final_approach(str(tmp_path)) is True
    assert json.loads((tmp_path / "hybrid_astar.json").read_text())["final_approach_m"] == 0.0
    assert ss.strip_final_approach(str(tmp_path)) is False            # off already
    assert ss.strip_feedback_tracking(str(tmp_path / "none")) is False
    assert ss.strip_final_approach(str(tmp_path / "none")) is False   # a differential robot: no Hybrid-A*


def test_combine_sequence_legs():
    def leg(i, state="SUCCEEDED", reason="", t=10.0):
        return {"id": i, "state": state, "reason": reason, "time_s": t, "wait_s": 100, "plan": {"cusps": len(i)},
                "paths": 2, "plans": 1, "cusp_stops": 1, "phases": {"follow": t}, "replans": {"cusp": 1},
                "slip_rms_deg": 30.0, "final": {"x": 1, "dist_m": 0.05}}
    r = ss.combine([leg("D"), leg("C"), leg("B", t=5.0)], 3)
    assert (r["state"], r["reason"], r["time_s"], r["phases"], r["replans"]) == \
        ("SUCCEEDED", "", 25.0, {"follow": 25.0}, {"cusp": 3})
    assert r["plan"] == {"cusps": 1} and r["final"]["dist_m"] == 0.05 and len(r["legs"]) == 3
    r = ss.combine([leg("D"), leg("C", "ABORTED", "no_progress")], 3)
    assert (r["state"], r["reason"]) == ("ABORTED", "C: no_progress")
    assert ss.line(2, r).startswith("s2: ") and ss.line(2, r["legs"][1], label="s2.C").startswith("s2.C: ")
    assert ss.combine([leg("D"), leg("C")], 3)["state"] == "INCOMPLETE"   # a leg missing without a failed one


def test_strip_self_filter(tmp_path):
    import json
    poly = [[0.72, 0.37], [0.72, -0.37], [-0.2, -0.37], [-0.2, 0.37]]
    (tmp_path / "pure_pursuit.json").write_text(json.dumps({"footprint": poly, "self_filter": poly}))
    sim = {"footprint": poly, "scan": {"self_filter": poly}}
    assert ss.strip_self_filter(str(tmp_path), sim) is True
    assert sim == {"footprint": poly}
    assert json.loads((tmp_path / "pure_pursuit.json").read_text()) == {"footprint": poly}
    assert ss.strip_self_filter(str(tmp_path), sim) is False       # none (any more)
    sim = {"scan": {"self_filter": poly, "z_min": 0.1}}
    ss.strip_self_filter(str(tmp_path), sim)
    assert sim == {"scan": {"z_min": 0.1}}


def _rendered(tmp_path, monkeypatch, robot, site):
    """The configs-only render run_scenario works on (sim_suite._profile, render.py: the assembler since nav modules
    P1b), in <tmp_path>/gen; the sites' maps live on the robots, so their existence is not checked here."""
    import json
    from conflib import sim_suite
    monkeypatch.setattr(sim_suite, "_map_exists", lambda path: True)
    ss._profile(REPO, robot, site, str(tmp_path))
    gen = tmp_path / "gen"
    return gen, (lambda name: json.loads((gen / name).read_text()) if (gen / name).exists() else None)


def test_no_self_filter_and_no_start_escape_on_the_assembled_render(tmp_path, monkeypatch):
    # --no-self-filter / --no-start-escape on the Hunter's real render: both are there, and each flag takes its own out
    gen, read = _rendered(tmp_path, monkeypatch, "hunter_se", "area_3p2x4p6_20261127")
    sim, pp, ha = read("sim2d.json"), read("pure_pursuit.json"), read("hybrid_astar.json")
    poly = [[0.72, 0.37], [0.72, -0.37], [-0.2, -0.37], [-0.2, 0.37]]          # footprint + self_filter_margin 0.05
    assert pp["self_filter"] == sim["scan"]["self_filter"] == read("cloud_to_scan.json")["self_filter"] == poly
    assert ha["start_escape_m"] == 1.0 and ha["start_escape_footprint"]
    assert ss.strip_self_filter(str(gen), sim) is True
    assert "scan" not in sim and "self_filter" not in read("pure_pursuit.json")
    assert {k: v for k, v in pp.items() if k != "self_filter"} == read("pure_pursuit.json")
    assert ss.strip_start_escape(str(gen)) is True
    assert read("hybrid_astar.json") == dict(ha, start_escape_m=0.0)
    assert ss.strip_self_filter(str(gen), sim) is False and ss.strip_start_escape(str(gen)) is False


def test_no_self_filter_and_no_start_escape_on_a_render_without_them(tmp_path, monkeypatch):
    # the Tracer (differential, no self_filter_margin): no Hybrid-A*, no self filter -- both flags report "none"
    gen, read = _rendered(tmp_path, monkeypatch, "tracer_mini", "garage_20261121")
    sim = read("sim2d.json")
    assert read("hybrid_astar.json") is None and "scan" not in sim and "self_filter" not in read("pure_pursuit.json")
    assert ss.strip_self_filter(str(gen), sim) is False and ss.strip_start_escape(str(gen)) is False


def test_no_feedback_tracking_and_no_final_approach_on_the_assembled_render(tmp_path, monkeypatch):
    # --no-feedback-tracking / --no-final-approach (near-goal, 90c80de) on the Hunter's real render: the assembled
    # pure_pursuit.json (pure_pursuit.yaml extra_defaults) and hybrid_astar.json (its default file) carry both keys, and
    # each flag turns only its own off; the Tracer (differential) has neither
    gen, read = _rendered(tmp_path, monkeypatch, "hunter_se", "area_3p2x4p6_20261127")
    pp, ha = read("pure_pursuit.json"), read("hybrid_astar.json")
    assert pp["feedback_tracking"] is True and (pp["feedback_k_heading"], pp["feedback_k_lateral"],
                                                pp["feedback_preview_s"]) == (3.0, 4.0, 0.4)
    assert ha["final_approach_m"] == 0.8
    assert ss.strip_feedback_tracking(str(gen)) is True
    assert read("pure_pursuit.json") == dict(pp, feedback_tracking=False)
    assert ss.strip_final_approach(str(gen)) is True and read("hybrid_astar.json") == dict(ha, final_approach_m=0.0)
    assert ss.strip_feedback_tracking(str(gen)) is False and ss.strip_final_approach(str(gen)) is False
    gen, read = _rendered(tmp_path / "tracer", monkeypatch, "tracer_mini", "garage_20261121")
    assert "feedback_tracking" not in read("pure_pursuit.json") and read("hybrid_astar.json") is None
    assert ss.strip_feedback_tracking(str(gen)) is False and ss.strip_final_approach(str(gen)) is False


def test_scenario_without_sim2d_and_with_start(tmp_path):
    sc = ss.load_scenario(write(tmp_path, BASE.replace("start: null", "start: {x: 1, y: 2}")))
    assert sc["sim2d"] == {} and sc["start"] == {"x": 1.0, "y": 2.0, "yaw_deg": 0.0}


@pytest.mark.parametrize("text, match", [
    (BASE + "extra: 1\n", "extra: unknown field"),
    (BASE.replace("goal: D", "goal: 3"), "goal: expected a non-empty string"),
    (BASE.replace("goal: D", "goal: []"), "goal: expected a non-empty string or a non-empty list"),
    (BASE.replace("goal: D", "goal: [D, 2]"), "goal: expected a non-empty string or a non-empty list"),
    (BASE.replace("seeds: 2", "seeds: 0"), "seeds: expected an integer >= 1"),
    (BASE.replace("start: null", "start: {x: 1}"), "start: expected null, {x, y, yaw_deg} or"),
    (BASE.replace("cap_s: 180", "cap_s: 0"), "cap_s: expected a number > 0"),
    (BASE.replace(", no_path_s: 15", ""), "wait: expected"),
    (BASE + "sim2d: {actuator: {latency: 1}}\n", r"sim2d.actuator.latency: unknown field"),
    (BASE + "sim2d: {pose_error: {tau_s: -1}}\n", r"sim2d.pose_error.tau_s: expected a number > 0"),
    (BASE + "sim2d: {self_points: {points: [[0, 0]], dropout: 1}}\n", r"sim2d.self_points.dropout: expected a prob"),
])
def test_bad_scenario(tmp_path, text, match):
    with pytest.raises(EnvError, match=match):
        ss.load_scenario(write(tmp_path, text))


def test_path_stats_and_wait():
    poses = [{"x": 0, "y": 0, "dir": 1}, {"x": 1, "y": 0, "dir": 1}, {"x": 1, "y": 1, "dir": -1},
             {"x": 0, "y": 1, "dir": -1}, {"x": 0, "y": 2, "dir": 1}]
    st = ss.path_stats(poses)
    assert st == {"poses": 5, "length_m": 4.0, "cusps": 2}
    w = {"base_s": 30, "per_m_s": 8, "per_cusp_s": 4, "cap_s": 180, "no_path_s": 15}
    assert ss.goal_wait(st, w) == 30 + 32 + 8
    assert ss.goal_wait({"length_m": 50, "cusps": 20}, w) == 180
    assert ss.goal_wait(None, w) == 180


def test_first_path_skips_errors_and_other_goals():
    recs = [{"id": "path", "t": 1, "msg": {"goal_id": "D_1", "poses": [], "error": "no path"}},
            {"id": "path", "t": 2, "msg": {"goal_id": "X", "poses": [{"x": 0, "y": 0}]}},
            {"id": "path", "t": 3, "msg": {"goal_id": "D_1-r1", "poses": [{"x": 0, "y": 0}]}}]
    assert ss.first_path(recs, "D_1")["t"] == 3
    assert ss.first_path(recs[:2], "D_1") is None


def test_phases_until_terminal_line():
    rec = lambda ts, m: {"ts": ts, "msg": "[pure_pursuit] " + m}   # noqa: E731
    pp = [rec(5.0, "goal old SUCCEEDED"), rec(10.0, "goal D_1 ACTIVE"), rec(10.0, "follow"), rec(14.0, "cusp_stop"),
          rec(15.5, "follow"), rec(20.0, "final_heading"), rec(23.0, "goal D_1 ABORTED (no_progress)"),
          rec(23.0, "follow")]
    ph, seq, end = ss.phases(pp, "D_1", 10.0, 23.2)
    assert ph == {"follow": 8.5, "cusp_stop": 1.5, "final_heading": 3.0}
    assert seq == ["follow", "cusp_stop", "follow", "final_heading"] and end == 23.0
    ph, _, end = ss.phases(pp[:6], "D_1", 10.0, 22.0)        # no terminal line: until t1
    assert ph["final_heading"] == 2.0 and end == 22.0


def test_slip_rms():
    straight = [(0.1 * i, 0.01 * i, 0.0, 0.0) for i in range(30)]          # 0.1 m/s along the heading
    assert ss.slip_rms_deg(straight) == 0.0
    back = [(0.1 * i, -0.01 * i, 0.0, 0.0) for i in range(30)]             # reversing: aligned too
    assert ss.slip_rms_deg(back) == 0.0
    crab = [(0.1 * i, 0.01 * i, 0.01 * i * math.tan(math.radians(20)), 0.0) for i in range(30)]
    assert abs(ss.slip_rms_deg(crab) - 20.0) < 0.2
    assert ss.slip_rms_deg([(0.1 * i, 0.0, 0.0, 0.0) for i in range(30)]) is None   # standing still


def test_analyze_and_line():
    goal = {"id": "D", "x": 0.31, "y": 0.23, "yaw_deg": -177.1}
    recs = [{"id": "sim_state", "t": 9.0, "msg": {"x": 0, "y": 0, "yaw": 0, "collisions": 0, "min_clearance": 1}},
            {"id": "path", "t": 10.5, "msg": {"goal_id": "D_1", "poses": [{"x": 0, "y": 0}]}},
            {"id": "path", "t": 11.5, "msg": {"goal_id": "D_1", "poses": [{"x": 0, "y": 0}]}},
            {"id": "path", "t": 12.5, "msg": {"goal_id": "D_1", "poses": [{"x": 1, "y": 0}]}},
            {"id": "sim_state", "t": 30.0, "msg": {"x": 0.3, "y": 0.2, "yaw": math.radians(178.0),
                                                   "collisions": 0, "min_clearance": 0.2}}]
    pp = [{"ts": 10.1, "msg": "[pure_pursuit] follow"}, {"ts": 15.0, "msg": "[pure_pursuit] replan 1 (cusp) for goal D_1"},
          {"ts": 25.0, "msg": "[pure_pursuit] replan 2 (cusp) for goal D_1"},
          {"ts": 27.0, "msg": "[pure_pursuit] replan 3 (final_heading) for goal D_1"},
          {"ts": 27.0, "msg": "[pure_pursuit] replan 9 (cusp) for goal other"},
          {"ts": 29.0, "msg": "[pure_pursuit] goal D_1 SUCCEEDED"}]
    r = ss.analyze(recs, pp, goal, "D_1", 10.0, 29.5, "SUCCEEDED", "", {"poses": 1, "length_m": 7, "cusps": 11}, 130)
    assert r["paths"] == 3 and r["plans"] == 2 and r["phases"] == {"follow": 18.9}
    assert r["final"]["yaw_deg"] == 178.0 and r["final"]["yaw_err_deg"] == -4.9
    assert r["time_s"] == 19.5
    text = ss.line(1, r)
    assert r["replans"] == {"cusp": 2, "final_heading": 1}
    assert text.startswith("s1:   19.5s SUCCEEDED:") and "follow 19s" in text and "11 cusps" in text
    assert "dxy 0.032" in text and "replans cusp 2 final_heading 1" in text
    t = ss.totals([r, dict(r, state="ABORTED", reason="no_progress", time_s=25.0)])
    assert t["succeeded"] == 1 and t["runs"] == 2 and t["ends"] == {"SUCCEEDED:": 1, "ABORTED:no_progress": 1}
    assert "1/2 SUCCEEDED" in ss.totals_text(t) and "replans 3.0 per run" in ss.totals_text(t)


def test_dataflow_has_no_bridge_and_records(tmp_path):
    robot = {"robot_id": "hunter_se", "kinematics": {"type": "ackermann"}}
    flow = ss.run_dataflow("/dn", REPO, "/gen", str(tmp_path), robot, "/run/sim2d.json")
    ids = [n["id"] for n in flow["nodes"]]
    assert "viz_bridge" not in ids and "scenario_recorder" in ids
    sim = next(n for n in flow["nodes"] if n["id"] == "sim2d")
    assert sim["args"] == "/run/sim2d.json"
    planner = next(n for n in flow["nodes"] if n["id"] == "astar_planner")
    assert "hybrid_astar" in planner["path"]
    nc = next(n for n in flow["nodes"] if n["id"] == "nav_command")
    assert nc["env"]["NAV_COMMAND_PORT"] == "19997"


def _report(succeeded, runs=8):
    return {"totals": {"succeeded": succeeded, "runs": runs}}


def test_cli_exit_codes(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(ss, "run_scenario", lambda *a, **k: _report(0))
    assert run.main(["scenario", UTURN, "--work", str(tmp_path / "w")]) == 1
    monkeypatch.setattr(ss, "run_scenario", lambda *a, **k: _report(7))
    assert run.main(["scenario", UTURN, "--work", str(tmp_path / "w"), "--require", "7"]) == 0
    assert run.main(["scenario", UTURN, "--work", str(tmp_path / "w")]) == 1
    monkeypatch.setattr(ss, "run_scenario", lambda *a, **k: _report(8))
    assert run.main(["scenario", UTURN, "--work", str(tmp_path / "w")]) == 0
    assert "8/8 SUCCEEDED" in capsys.readouterr().out
    seen = {}
    monkeypatch.setattr(ss, "run_scenario", lambda *a, **k: seen.update(k) or _report(8))
    assert run.main(["scenario", UTURN, "--work", str(tmp_path / "w"), "--no-self-filter"]) == 0
    assert seen["no_self_filter"] is True
    assert run.main(["scenario", UTURN, "--work", str(tmp_path / "w"), "--no-start-escape"]) == 0
    assert seen["no_start_escape"] is True
    assert run.main(["scenario", UTURN, "--work", str(tmp_path / "w"), "--no-carrot-extend"]) == 0
    assert seen["no_carrot_extend"] is True
    assert run.main(["scenario", UTURN, "--work", str(tmp_path / "w"), "--no-feedback-tracking",
                     "--no-final-approach"]) == 0
    assert seen["no_feedback_tracking"] is True and seen["no_final_approach"] is True


def test_cli_bad_scenario_exit2(tmp_path, capsys):
    assert run.main(["scenario", write(tmp_path, "scenario: x\n"), "--work", str(tmp_path / "w")]) == 2
    assert "robot" in capsys.readouterr().err


# --- a robot package (R3): run.py scenario --robot / --site / --package / --workspace ---------------------------------

def _pkg_helpers():
    import sys
    sys.path.insert(0, os.path.join(REPO, "tools", "profile", "tests"))
    from test_layout import make_package
    from test_package_manifest import future_package
    return make_package, future_package


def test_override_robot_and_site(tmp_path):
    sc = ss.load_scenario(write(tmp_path, BASE))
    assert ss.override(sc) == sc
    same = ss.override(sc, "hunter_se", "area_3p2x4p6_20261127")
    assert same == sc and "file_robot" not in same
    o = ss.override(sc, "pkgbot", "pkgsite")
    assert (o["robot"], o["site"], o["file_robot"], o["file_site"]) == ("pkgbot", "pkgsite", "hunter_se",
                                                                         "area_3p2x4p6_20261127")
    assert sc["robot"] == "hunter_se"                     # the loaded scenario is not changed
    with pytest.raises(EnvError, match="--robot"):
        ss.override(sc, "")


def test_run_scenario_renders_the_package_robot(tmp_path, monkeypatch):
    """With a Layout holding a package and --robot / --site: the package's robot is rendered (its own chassis default)
    into the work directory, the goal is looked up in the package's site; nothing is written into the tree."""
    from profile_lib.layout import Layout
    make_package, _ = _pkg_helpers()
    pkg = make_package(tmp_path)
    lay = Layout(REPO, pkg, str(tmp_path / "ws"))
    monkeypatch.setattr(ss, "check_stack", lambda *a, **k: None)
    monkeypatch.setattr(ss, "check_leftovers", lambda: None)
    monkeypatch.setattr(ss, "_thermal_wait", lambda progress: None)
    seen = {}

    class Stop(Exception):
        pass

    def run_one(k, sc, goals, robot_d, dora_nav, repo, gen, work, base_sim2d, ideal):
        seen.update(sc=sc, goals=goals, robot=robot_d["robot"], repo=repo, gen=gen)
        raise Stop()
    monkeypatch.setattr(ss, "run_one", run_one)
    work = str(tmp_path / "ws" / "conformance" / "scenario_t")
    with pytest.raises(Stop):
        ss.run_scenario(lay, write(tmp_path, BASE), work, robot="pkgbot", site="pkgsite", progress=lambda m: None)
    assert seen["robot"] == "pkgbot" and seen["sc"]["site"] == "pkgsite" and seen["sc"]["file_robot"] == "hunter_se"
    assert [g["id"] for g in seen["goals"]] == ["D"] and seen["goals"][0]["x"] == 1.0     # pkgsite's D (sim_box)
    assert seen["repo"].package == pkg and seen["gen"] == os.path.join(work, "gen")
    import json
    with open(os.path.join(work, "gen", "chassis.json")) as f:
        assert json.load(f)["stop_hold_s"] == 0.4         # the package's driver default
    missing = BASE.replace("goal: D", "goal: Z")
    with pytest.raises(EnvError, match="site pkgsite has no test_goal 'Z'"):
        ss.run_scenario(lay, write(tmp_path, missing), work, robot="pkgbot", site="pkgsite", progress=lambda m: None)


def test_cli_package_and_workspace(tmp_path, monkeypatch, capsys):
    make_package, future_package = _pkg_helpers()
    pkg = make_package(tmp_path)
    ws = str(tmp_path / "ws")
    seen = {}
    monkeypatch.setattr(ss, "run_scenario", lambda *a, **k: seen.update(k, repo=a[0], work=a[2]) or _report(8))
    assert run.main(["scenario", UTURN, "--robot", "pkgbot", "--site", "pkgsite", "--package", pkg,
                     "--workspace", ws]) == 0
    assert seen["repo"].package == pkg and seen["repo"].workspace == ws
    assert (seen["robot"], seen["site"]) == ("pkgbot", "pkgsite")
    assert seen["work"] == os.path.join(ws, "conformance", "scenario_hunter_uturn")
    seen.clear()
    assert run.main(["scenario", UTURN, "--work", str(tmp_path / "w")]) == 0    # the tree, the file's robot / site
    assert seen["repo"].package is None and seen["robot"] is None and seen["site"] is None
    capsys.readouterr()
    assert run.main(["scenario", UTURN, "--package", pkg]) == 2                # a package needs a workspace
    assert "needs --workspace" in capsys.readouterr().err
    seen.clear()
    future = future_package(tmp_path / "f")
    assert run.main(["scenario", UTURN, "--robot", "pkgbot", "--site", "pkgsite", "--package", future,
                     "--workspace", ws]) == 2
    assert "requires robot_profile >=1.4,<2" in capsys.readouterr().err and seen == {}    # refused before any run
