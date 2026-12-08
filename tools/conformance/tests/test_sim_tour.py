"""sim_tour: drives sim2d around a list of waypoints with the truth (make_dataset; nav modules P2, spec 12.3)."""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "nodes"))
from sim_tour import tour_cmd  # noqa: E402


def test_turns_in_place_then_drives_and_advances():
    wps = [(1.0, 1.0), (2.0, 1.0)]
    v, w, i = tour_cmd((0.0, 0.0, 0.0), wps, 0)            # 45 deg off: more than 0.5 rad -> turn in place
    assert v == 0.0 and w == 0.6 and i == 0
    v, w, i = tour_cmd((0.0, 0.0, math.radians(44)), wps, 0)   # nearly facing it: drive, steer a little
    assert v == 0.2 and 0 < w < 0.6 and i == 0
    v, w, i = tour_cmd((0.95, 0.95, 0.0), wps, 0)          # within reach_m: the next waypoint
    assert i == 1


def test_stops_after_the_last_waypoint():
    assert tour_cmd((2.0, 1.0, 0.0), [(1.0, 1.0), (2.0, 1.0)], 1) == (0.0, 0.0, 2)
    assert tour_cmd((2.0, 1.0, 0.0), [(1.0, 1.0), (2.0, 1.0)], 2) == (0.0, 0.0, 2)


# --- nav modules P3: the final heading, the collision report, conflib/tour.py ---

import pytest  # noqa: E402

from conflib.report import EnvError  # noqa: E402
from conflib.tour import check_tour, read_tour_log, tour_node, wait_tour  # noqa: E402


def test_after_the_waypoints_it_turns_to_the_final_yaw():
    v, w, i = tour_cmd((1.0, 0.0, 0.0), [(1.0, 0.0)], 1, final_yaw=math.radians(90))
    assert v == 0 and w > 0 and i == 1


def test_it_is_done_once_the_final_yaw_is_reached():
    assert tour_cmd((1.0, 0.0, math.radians(89)), [(1.0, 0.0)], 1, final_yaw=math.radians(90)) == (0, 0, 2)
    assert tour_cmd((1.0, 0.0, 0.0), [(1.0, 0.0)], 2, final_yaw=math.radians(90)) == (0, 0, 2)   # done stays done


def test_without_a_final_yaw_the_old_behaviour_stays():
    assert tour_cmd((1.0, 0.0, 0.0), [(1.0, 0.0)], 1) == (0, 0, 1)


def test_read_tour_log_reads_the_done_line():
    assert read_tour_log("x\nsim_tour: done, collisions 3, min_clearance 0.12 m\n") == (True, 3, 0.12)
    assert read_tour_log("sim_tour: start\n") == (False, None, None)


def test_a_tour_that_hit_the_world_is_an_env_error():   # Review Focus 2
    with pytest.raises(EnvError, match="hit the world 3 time"):
        check_tour(True, 3, 0.12, "make_dataset")
    check_tour(True, 0, 0.6, "make_dataset")
    check_tour(False, None, None, "make_dataset")          # stopped by the time limit: the caller says so, no error here


def test_wait_tour_gives_up_at_the_deadline(tmp_path):
    t = [0.0]
    out = wait_tour(str(tmp_path / "missing.jsonl"), 10.0, poll_s=1.0, clock=lambda: t[0],
                    sleep=lambda s: t.__setitem__(0, t[0] + s))
    assert out == (False, None, None) and t[0] >= 10.0


def test_wait_tour_returns_once_the_tour_is_done(tmp_path):
    log = tmp_path / "log_sim_tour.jsonl"
    log.write_text("sim_tour: done, collisions 0, min_clearance 0.61 m\n")
    assert wait_tour(str(log), 10.0, clock=lambda: 0.0, sleep=lambda s: None) == (True, 0, 0.61)


def test_tour_node_passes_the_waypoints_and_the_final_yaw():
    n = tour_node([(1.0, -0.3), (0.0, 0.0)], 4.4)
    assert n["id"] == "sim_tour" and n["inputs"]["sim_state"] == "sim2d/sim_state" and n["outputs"] == ["cmd_vel"]
    assert n["env"]["SIM_TOUR_WAYPOINTS"] == "[[1.0, -0.3], [0.0, 0.0]]" and n["env"]["SIM_TOUR_FINAL_YAW_DEG"] == "4.4"
    assert "SIM_TOUR_FINAL_YAW_DEG" not in tour_node([(1.0, 0.0)])["env"]


def test_make_dataset_uses_the_shared_tour_with_the_final_yaw():
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    import make_dataset
    flow = make_dataset.dataset_flow("/core", "/gen", "/out.navrec", [(1.0, -0.3)], True, final_yaw_deg=4.4)
    tour = next(n for n in flow["nodes"] if n["id"] == "sim_tour")
    assert tour == tour_node([(1.0, -0.3)], 4.4)
    a = make_dataset.parse_args(["--robot", "r", "--site", "s", "--out", "/o.navrec", "--final-yaw-deg", "4.4"])
    assert a.final_yaw_deg == 4.4


# --- P3 Task 7: a mapping tour starts only once the mapper is ready (its first node is the start pose) ---

from sim_tour import may_start  # noqa: E402


def test_with_a_ready_input_it_waits_for_ready_then_holds():
    assert not may_start(10.0, t_first_state=0.0, ready_at=None, wait_ready=True, hold_s=1.0)   # never ready: no move
    assert not may_start(10.5, t_first_state=0.0, ready_at=10.0, wait_ready=True, hold_s=1.0)
    assert may_start(11.0, t_first_state=0.0, ready_at=10.0, wait_ready=True, hold_s=1.0)


def test_without_a_ready_input_it_holds_from_the_first_state():
    assert not may_start(4.9, t_first_state=0.0, ready_at=None, wait_ready=False, hold_s=5.0)
    assert may_start(5.0, t_first_state=0.0, ready_at=None, wait_ready=False, hold_s=5.0)
    assert not may_start(5.0, t_first_state=None, ready_at=None, wait_ready=False, hold_s=0.0)
    assert may_start(0.0, t_first_state=0.0, ready_at=None, wait_ready=False, hold_s=0.0)   # make_dataset: at once


def test_tour_node_wires_ready_and_the_hold():
    n = tour_node([(1.0, 0.0)], 4.4, hold_s=1.0, ready="carto/state")
    assert n["inputs"]["ready"] == "carto/state" and n["env"]["SIM_TOUR_WAIT_READY"] == "1"
    assert n["env"]["SIM_TOUR_HOLD_S"] == "1"
    plain = tour_node([(1.0, 0.0)])
    assert "ready" not in plain["inputs"] and "SIM_TOUR_WAIT_READY" not in plain["env"]
    assert "SIM_TOUR_HOLD_S" not in plain["env"]
