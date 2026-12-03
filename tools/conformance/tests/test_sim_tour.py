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
