"""Tests for scenario dynamic sim2d boxes, conditional cmd_gate/scan wiring, and gate_state safety aggregation."""
import json
import os

from conflib import scenario_suite as ss
from conflib.sim_suite import sim_dataflow
from profile_lib.assemble_sim import assemble_sim
from profile_lib.layout import Layout
from profile_lib.schema import load_robot, load_site

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
FIXTURE_PKG = os.path.join(os.path.dirname(__file__), "fixtures", "safety_box_pkg")
SCENARIO_YAML = os.path.join(FIXTURE_PKG, "scenarios", "safety_dynamic_obstacle.yaml")
SAFETY_ROBOT_YAML = os.path.join(FIXTURE_PKG, "robots", "safety_diff", "robot.yaml")
TRACER_YAML = os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")
SITE_YAML = os.path.join(REPO, "sites", "sim_box_3p2x4p6", "site.yaml")


def test_sim_dataflow_wires_scan_on_cmd_gate_only_when_collision_monitor_enabled(tmp_path):
    tracer = load_robot(TRACER_YAML)
    df_tracer = sim_dataflow(REPO, REPO, "/gen", str(tmp_path), "/bridge", 19997, robot=tracer)
    gate_tracer = next(n for n in df_tracer["nodes"] if n["id"] == "cmd_gate")
    assert "scan" not in gate_tracer["inputs"]

    safety_robot = load_robot(SAFETY_ROBOT_YAML)
    df_safety = sim_dataflow(REPO, REPO, "/gen", str(tmp_path), "/bridge", 19997, robot=safety_robot)
    gate_safety = next(n for n in df_safety["nodes"] if n["id"] == "cmd_gate")
    assert gate_safety["inputs"]["scan"] == "sim2d/scan"

    # assemble_sim (used by L2) must also wire cmd_gate scan conditionally
    lay = Layout(REPO, FIXTURE_PKG, str(tmp_path / "ws"))
    site = load_site(SITE_YAML)
    asm = assemble_sim(safety_robot, site, lay, REPO, "/gen")
    asm_gate = next(n for n in asm.nodes if n["id"] == "cmd_gate")
    assert asm_gate["inputs"]["scan"] == {"source": "sim2d/scan", "queue_size": 2}


def test_scenario_suite_passes_sim2d_boxes_and_records_gate_state(tmp_path, monkeypatch):
    sc = ss.load_scenario(SCENARIO_YAML)
    assert len(sc["sim2d"]["boxes"]) == 1
    assert sc["sim2d"]["boxes"][0]["t_off"] == 13.0

    safety_robot = load_robot(SAFETY_ROBOT_YAML)
    flow = ss.run_dataflow(REPO, REPO, "/gen", str(tmp_path), safety_robot, "/run/sim2d.json")
    rec = next(n for n in flow["nodes"] if n["id"] == "scenario_recorder")
    assert rec["inputs"]["gate_state"] == "cmd_gate/state"

    # Exercise run_one with stubbed dora + nav client to verify boxes are written into run_1/sim2d.json
    class FakeClient:
        def __init__(self):
            self.calls = 0

        def request(self, cmd, **kw):
            if cmd == "status":
                self.calls += 1
                if self.calls == 1:
                    return {"ok": True, "status": {"gate": {"armed": False}, "stale": []}}
                if self.calls == 2:
                    return {"ok": True, "status": {"gate": {"armed": True}, "stale": []}}
                return {"ok": True, "status": {"gate": {"armed": True}, "stale": [],
                                               "goal": {"id": "B_1", "state": "SUCCEEDED", "reason": ""}}}
            if cmd == "goal":
                return {"result": "ok", "goal_id": kw["goal_id"]}
            return {"result": "ok"}

    monkeypatch.setattr(ss, "_client", lambda: FakeClient())
    monkeypatch.setattr(ss, "_sleep", lambda s: None)
    monkeypatch.setattr(ss.dora_util, "start", lambda yml, name, rundir: "fake-uuid")
    monkeypatch.setattr(ss.dora_util, "stop", lambda name: None)
    monkeypatch.setattr(ss.dora_util, "log_dir", lambda rundir, uuid: rundir)
    monkeypatch.setattr(ss, "read_node_log", lambda p: [])

    base_sim2d = {"map_yaml": "/tmp/m.yaml", "start": [0, 0, 0], "footprint": [[0.2, 0.2], [0.2, -0.2], [-0.2, -0.2], [-0.2, 0.2]]}
    goal = {"id": "B", "x": 3.5, "y": 2.1, "yaw_deg": 0.0}
    res = ss.run_one(1, sc, [goal], safety_robot, REPO, REPO, "/gen", str(tmp_path), base_sim2d, ideal=False)
    assert res["state"] == "SUCCEEDED"

    sim_doc = json.loads((tmp_path / "run_1" / "sim2d.json").read_text())
    assert sim_doc["boxes"] == sc["sim2d"]["boxes"]


def test_scenario_suite_aggregates_gate_state_safety_events():
    recs = [
        {"t": 10.0, "id": "sim_state", "msg": {"x": 1.0, "y": 1.6, "yaw": 0.0, "collisions": 0, "min_clearance": 0.2}},
        {"t": 11.0, "id": "gate_state", "msg": {"reason": "ok", "armed": True, "estop": False,
                                                "safety": {"collision": "ok", "speed_scale": 1.0, "smoothed": True}}},
        {"t": 12.0, "id": "gate_state", "msg": {"reason": "ok", "armed": True, "estop": False,
                                                "safety": {"collision": "collision_slow:slowdown", "speed_scale": 0.5, "smoothed": True}}},
        {"t": 13.0, "id": "gate_state", "msg": {"reason": "ok", "armed": True, "estop": False,
                                                "safety": {"collision": "collision_approach:approach", "speed_scale": 0.25, "smoothed": True}}},
        {"t": 14.0, "id": "gate_state", "msg": {"reason": "ok", "armed": True, "estop": False,
                                                "safety": {"collision": "collision_stop:stop", "speed_scale": 0.0, "smoothed": False}}},
        {"t": 15.0, "id": "gate_state", "msg": {"reason": "ok", "armed": True, "estop": False,
                                                "safety": {"collision": "collision_stop:stop", "speed_scale": 0.0, "smoothed": False}}},
        {"t": 16.0, "id": "gate_state", "msg": {"reason": "ok", "armed": True, "estop": False,
                                                "safety": {"collision": "ok", "speed_scale": 1.0, "smoothed": True}}},
        {"t": 18.0, "id": "sim_state", "msg": {"x": 3.5, "y": 2.1, "yaw": 0.0, "collisions": 0, "min_clearance": 0.15}},
    ]
    goal = {"id": "B", "x": 3.5, "y": 2.1, "yaw_deg": 0.0}
    res = ss.analyze(recs, [], goal, "B_1", 10.0, 18.0, "SUCCEEDED", "", {"poses": 10, "length_m": 2.5, "cusps": 0}, 40.0)
    assert res["safety_events"] == {"slowdown": 1, "approach": 1, "stop": 2, "min_speed_scale": 0.0}

    # Legacy runs without safety payload must NOT include safety_events
    legacy_recs = [
        {"t": 10.0, "id": "gate_state", "msg": {"reason": "ok", "armed": True, "estop": False}},
        {"t": 18.0, "id": "sim_state", "msg": {"x": 3.5, "y": 2.1, "yaw": 0.0, "collisions": 0, "min_clearance": 0.5}},
    ]
    res_legacy = ss.analyze(legacy_recs, [], goal, "B_1", 10.0, 18.0, "SUCCEEDED", "", None, 40.0)
    assert "safety_events" not in res_legacy


def test_max_temp_tolerates_none_read_from_sysfs(tmp_path, monkeypatch):
    good = tmp_path / "z0"
    good.write_text("45000\n")
    bad = tmp_path / "z1"
    bad.write_text("0\n")

    real_open = open

    class _NoneReader:
        def __enter__(self):
            return self
        def __exit__(self, *a):
            return False
        def read(self):
            return None

    monkeypatch.setattr(ss.glob, "glob", lambda pat: [str(good), str(bad)])
    monkeypatch.setattr("builtins.open", lambda p, *a, **k: _NoneReader() if str(p) == str(bad) else real_open(p, *a, **k))
    assert ss._max_temp() == 45000
