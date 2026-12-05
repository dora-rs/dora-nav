"""Ackermann kinematics in the robot profile, the global planner slot chosen by kinematics, and the derivations only
an Ackermann robot gets (Hunter SE plan 2, Task 4). Profiles are the Tracer's robot.yaml with the kinematics changed,
written to tmp_path."""
import math
import os

import pytest
import yaml

from profile_lib.render_configs import _grow, planner_for, render_configs
from profile_lib.render_dataflow import render_dataflow
from profile_lib.schema import ProfileError, load_robot, load_site

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
TRACER = os.path.join(REPO, "robots", "tracer_mini", "robot.yaml")
SITE = os.path.join(REPO, "sites", "garage_20261121", "site.yaml")
ANGLE = math.atan(0.6 / 1.9)


def _tracer_doc():
    with open(TRACER) as f:
        doc = yaml.safe_load(f)
    doc.pop("studio", None)          # the model path is relative to robots/tracer_mini
    return doc


def _ackermann_doc(**kin):
    doc = _tracer_doc()
    k = {"type": "ackermann", "max_linear": 0.3, "wheelbase": 0.6, "max_steering_angle": ANGLE, "max_reverse": 0.2}
    k.update(kin)
    doc["modules"].pop("astar_planner", None)       # the Tracer's grid-planner tuning is not this robot's planner
    doc["kinematics"] = {key: v for key, v in k.items() if v is not None}
    return doc


def _write(tmp_path, doc, name="ackermann_test_bot"):
    doc = dict(doc, robot=name)
    d = tmp_path / "robots" / name
    d.mkdir(parents=True)
    p = d / "robot.yaml"
    p.write_text(yaml.safe_dump(doc))
    return str(p)


def _load(tmp_path, doc):
    return load_robot(_write(tmp_path, doc))


def test_ackermann_loads_and_derives(tmp_path):
    k = _load(tmp_path, _ackermann_doc())["kinematics"]
    assert k["type"] == "ackermann"
    assert k["min_turning_radius"] == pytest.approx(1.9)
    assert k["max_angular"] == pytest.approx(0.3 / 1.9)
    assert (k["wheelbase"], k["max_reverse"]) == (0.6, 0.2)
    given = _load(tmp_path / "b", _ackermann_doc(max_angular=0.05))["kinematics"]
    assert given["max_angular"] == 0.05            # a given max_angular is kept


@pytest.mark.parametrize("field", ["wheelbase", "max_steering_angle"])
def test_ackermann_needs_wheelbase_and_angle(tmp_path, field):
    with pytest.raises(ProfileError, match="kinematics." + field):
        _load(tmp_path, _ackermann_doc(**{field: None}))


@pytest.mark.parametrize("angle", [0.0, math.pi / 2, -0.1, 2.0])
def test_steering_angle_bounds(tmp_path, angle):
    with pytest.raises(ProfileError, match="kinematics.max_steering_angle"):
        _load(tmp_path, _ackermann_doc(max_steering_angle=angle))


# max_reverse is allowed on a differential robot since the plan 4 wrap-up (W6, tests/test_p4_params.py)
@pytest.mark.parametrize("field,value", [("wheelbase", 0.6), ("max_steering_angle", 0.3)])
def test_differential_rejects_ackermann_fields(tmp_path, field, value):
    doc = _tracer_doc()
    doc["kinematics"][field] = value
    with pytest.raises(ProfileError, match="kinematics." + field):
        _load(tmp_path, doc)


def test_differential_kinematics_defaults():
    k = load_robot(TRACER)["kinematics"]
    assert k["min_turning_radius"] is None and k["max_reverse"] == 0.0
    assert k["wheelbase"] is None and k["max_steering_angle"] is None


@pytest.mark.parametrize("value", [-0.1, 0.31])
def test_max_reverse_bounds(tmp_path, value):
    with pytest.raises(ProfileError, match="kinematics.max_reverse"):
        _load(tmp_path, _ackermann_doc(max_reverse=value))


def test_planner_slot(tmp_path):
    assert planner_for(load_robot(TRACER)) == (
        "astar_planner.json", "modules/planner/global_planner/astar_planner_dora/astar_planner_dora_node")
    robot = _load(tmp_path, _ackermann_doc())
    assert planner_for(robot) == (
        "hybrid_astar.json", "modules/planner/global_planner/hybrid_astar_dora/hybrid_astar_dora_node")
    site = load_site(SITE)
    text = render_dataflow(robot, site, REPO)
    nodes = {n["id"]: n for n in yaml.safe_load(text)["nodes"]}
    assert nodes["astar_planner"]["path"].endswith("hybrid_astar_dora/hybrid_astar_dora_node")
    assert nodes["astar_planner"]["args"] == "gen/hybrid_astar.json"
    files = render_configs(robot, site, {}, REPO)
    assert "hybrid_astar.json" in files and "astar_planner.json" not in files
    tracer = render_configs(load_robot(TRACER), site, {}, REPO)
    assert "astar_planner.json" in tracer and "hybrid_astar.json" not in tracer


def test_ackermann_derived_keys(tmp_path):
    robot = _load(tmp_path, _ackermann_doc())
    files = render_configs(robot, load_site(SITE), {}, REPO)
    pp = files["pure_pursuit.json"]
    assert pp["allow_reversing"] is True and pp["max_reverse_vel"] == 0.2
    assert pp["max_curvature"] == pytest.approx(1 / 1.9)
    assert pp["use_rotate_to_heading"] is False and pp["final_heading_in_place"] is False
    assert files["cmd_gate.json"]["min_vx"] == -0.2
    assert files["sim2d.json"]["kinematics"] == {"type": "ackermann", "wheelbase": 0.6, "max_steering_angle": ANGLE}
    h = files["hybrid_astar.json"]
    assert h["minimum_turning_radius"] == pytest.approx(1.9) and h["allow_reverse"] is True
    assert h["map_yaml"] == load_site(SITE)["map"]["grid_yaml"]
    want = _grow(robot["base"]["footprint"], 0.15)     # the stop zone margin plus the planner's clearance
    assert [c for p in h["footprint"] for c in p] == pytest.approx([c for p in want for c in p])
    nr = _load(tmp_path / "b", _ackermann_doc(max_reverse=0.0))
    assert render_configs(nr, load_site(SITE), {}, REPO)["hybrid_astar.json"]["allow_reverse"] is False


def test_wrong_planner_module_rejected(tmp_path):
    doc = _ackermann_doc()
    doc["modules"] = {"astar_planner": {"inflation_radius": 0.5}}
    robot = _load(tmp_path, doc)
    with pytest.raises(ProfileError, match=r"modules.astar_planner.*hybrid_astar"):
        render_configs(robot, load_site(SITE), {}, REPO)
    doc = _tracer_doc()
    doc["modules"]["hybrid_astar"] = {"allow_reverse": False}
    robot = _load(tmp_path / "b", doc)
    with pytest.raises(ProfileError, match=r"modules.hybrid_astar.*astar_planner"):
        render_configs(robot, load_site(SITE), {}, REPO)


def test_tracer_configs_have_no_ackermann_keys():
    files = render_configs(load_robot(TRACER), load_site(SITE), {}, REPO)
    for key in ("allow_reversing", "max_reverse_vel", "max_curvature", "final_heading_in_place"):
        assert key not in files["pure_pursuit.json"]
    assert "min_vx" not in files["cmd_gate.json"]
    assert "kinematics" not in files["sim2d.json"]


# --- U-turn keys (docs/superpowers/plans/2026-11-29-uturn.md): Ackermann-only pure_pursuit keys, the replan wiring ---

UTURN_KEYS = {"cusp_dwell_s": 0.5, "cusp_tolerance": 0.03, "cusp_latch": True, "cusp_standstill_vel": 0.03,
              "standstill_timeout_s": 2.0, "progress_heading_rad": 0.17, "replan_at_cusp": True,
              "replan_timeout_s": 3.0, "replan_min_move_m": 0.05, "final_heading_replans": 3, "publish_phase": True,
              "carrot_extend": True, "feedback_tracking": True, "feedback_k_heading": 3.0,
              "feedback_k_lateral": 4.0, "feedback_preview_s": 0.4}


def test_ackermann_uturn_keys_rendered_and_tunable(tmp_path):
    pp = render_configs(_load(tmp_path, _ackermann_doc()), load_site(SITE), {}, REPO)["pure_pursuit.json"]
    assert {k: pp[k] for k in UTURN_KEYS} == UTURN_KEYS
    doc = _ackermann_doc()
    doc["modules"]["pure_pursuit"] = dict(doc["modules"].get("pure_pursuit") or {}, cusp_dwell_s=0.8,
                                          replan_at_cusp=False, final_heading_replans=1)
    pp = render_configs(_load(tmp_path / "b", doc), load_site(SITE), {}, REPO)["pure_pursuit.json"]
    assert (pp["cusp_dwell_s"], pp["replan_at_cusp"], pp["final_heading_replans"]) == (0.8, False, 1)
    doc["modules"]["pure_pursuit"]["cusp_latch"] = 1        # a number where the default is true/false
    with pytest.raises(ProfileError, match=r"modules.pure_pursuit.cusp_latch: expected true/false"):
        render_configs(_load(tmp_path / "c", doc), load_site(SITE), {}, REPO)


def test_differential_rejects_uturn_keys(tmp_path):
    files = render_configs(load_robot(TRACER), load_site(SITE), {}, REPO)
    assert not set(UTURN_KEYS) & set(files["pure_pursuit.json"])
    doc = _tracer_doc()
    doc["modules"]["pure_pursuit"] = dict(doc["modules"].get("pure_pursuit") or {}, replan_at_cusp=True)
    with pytest.raises(ProfileError, match=r"modules.pure_pursuit.replan_at_cusp: only an Ackermann robot"):
        render_configs(_load(tmp_path, doc), load_site(SITE), {}, REPO)


def test_replan_wiring_ackermann_only(tmp_path):
    site = load_site(SITE)
    ack = {n["id"]: n for n in yaml.safe_load(render_dataflow(_load(tmp_path, _ackermann_doc()), site, REPO))["nodes"]}
    assert ack["astar_planner"]["inputs"]["replan"] == "pure_pursuit/replan"
    assert ack["astar_planner"]["outputs"] == ["path", "costmap", "plan_info"]
    assert ack["pure_pursuit"]["outputs"] == ["cmd_vel", "goal_status", "replan", "phase"]
    log = ack["nav_logger"]["inputs"]
    assert (log["replan"], log["controller_phase"], log["plan_info"]) == \
        ("pure_pursuit/replan", "pure_pursuit/phase", "astar_planner/plan_info")
    tr = {n["id"]: n for n in yaml.safe_load(render_dataflow(load_robot(TRACER), site, REPO))["nodes"]}
    assert "replan" not in tr["astar_planner"]["inputs"] and tr["astar_planner"]["outputs"] == ["path", "costmap"]
    assert tr["pure_pursuit"]["outputs"] == ["cmd_vel", "goal_status"]
    assert not {"replan", "controller_phase", "plan_info"} & set(tr["nav_logger"]["inputs"])


HUNTER = os.path.join(REPO, "robots", "hunter_se", "robot.yaml")
HUNTER_SITE = os.path.join(REPO, "sites", "area_3p2x4p6_20261127", "site.yaml")


def _hunter_doc(**kin):
    with open(HUNTER) as f:
        doc = yaml.safe_load(f)
    doc.pop("studio", None)
    doc["kinematics"].update(kin)
    return doc


def test_hunter_steering_limit_fits_the_driver_inner_cap():
    # Orin P4A shakedown curve/cusp (2026-12-04): the controller saturated at the centre limit
    # 0.2636, an inner wheel angle of 0.3000092 > the driver's 0.30 cap, and the /2 driver
    # disarmed. The centre limit every planner/controller uses must fit the driver's cap.
    from profile_lib.geometry import ackermann_inner_angle
    files = render_configs(load_robot(HUNTER), load_site(HUNTER_SITE), {}, REPO)
    c = files["chassis.json"]
    assert ackermann_inner_angle(c["max_steering_angle"], c["wheelbase"], c["track_width"]) <= c["max_inner_steer"]
    centre = math.atan(c["wheelbase"] * files["pure_pursuit.json"]["max_curvature"])
    assert ackermann_inner_angle(centre, c["wheelbase"], c["track_width"]) <= c["max_inner_steer"]


def test_centre_steering_limit_over_the_driver_inner_cap_is_refused(tmp_path):
    robot = load_robot(_write(tmp_path, _hunter_doc(max_steering_angle=0.2636), "hunter_over_cap"))
    with pytest.raises(ProfileError, match="max_inner_steer"):
        render_configs(robot, load_site(HUNTER_SITE), {}, REPO)
