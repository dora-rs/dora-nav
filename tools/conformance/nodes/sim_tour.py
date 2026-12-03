#!/usr/bin/env python3
"""sim_tour -- drives sim2d around a list of waypoints with the truth (nav modules P2, spec 12.3: a test fixture of
make_dataset.py, not navigation: no planner, no cmd_gate, no real chassis). Turns in place while the heading error is
above 0.5 rad, else drives at v and steers; a waypoint within reach_m is done; after the last one it turns in place
to SIM_TOUR_FINAL_YAW_DEG when given (P3: make_sim_map ends the map on the start pose), then stops and says once
"sim_tour: done, collisions <n>, min_clearance <m> m" (the largest collision count and the smallest clearance sim2d
reported during the tour; conflib/tour.py reads it).

env    SIM_TOUR_WAYPOINTS  JSON [[x, y], ...] in the map frame
       SIM_TOUR_FINAL_YAW_DEG  optional: the heading to end on (degrees, map frame)
inputs tick (dora/timer/millis/50), sim_state (sim2d's truth {"x","y","yaw",...})
outputs cmd_vel {"linear": {"x"}, "angular": {"z"}}"""
import json
import math
import os

TURN_RAD = 0.5
GAIN = 2.0
FINAL_YAW_TOL = math.radians(2.0)


def done_index(waypoints, final_yaw=None):
    """The i of tour_cmd once the tour is done: past the waypoints, and past the final turn when there is one."""
    return len(waypoints) + (1 if final_yaw is not None else 0)


def tour_cmd(pose, waypoints, i, v=0.2, w_max=0.6, reach_m=0.15, final_yaw=None):
    """(v, w, i): the command toward waypoints[i] from pose (x, y, yaw); i advances past every waypoint within
    reach_m. After the last one: without final_yaw (0, 0, len(waypoints)) = done; with it, a turn in place toward
    final_yaw (rad) until within FINAL_YAW_TOL, then (0, 0, len(waypoints) + 1) = done (done_index)."""
    x, y, yaw = pose
    end = done_index(waypoints, final_yaw)
    if i >= end:
        return 0.0, 0.0, end
    while i < len(waypoints) and math.hypot(waypoints[i][0] - x, waypoints[i][1] - y) <= reach_m:
        i += 1
    if i >= len(waypoints):
        if final_yaw is None:
            return 0.0, 0.0, end
        e = math.atan2(math.sin(final_yaw - yaw), math.cos(final_yaw - yaw))
        if abs(e) <= FINAL_YAW_TOL:
            return 0.0, 0.0, end
        return 0.0, max(-w_max, min(w_max, GAIN * e)), len(waypoints)
    e = math.atan2(waypoints[i][1] - y, waypoints[i][0] - x) - yaw
    e = math.atan2(math.sin(e), math.cos(e))
    if abs(e) > TURN_RAD:
        return 0.0, math.copysign(w_max, e), i
    return v, max(-w_max, min(w_max, GAIN * e)), i


def main():
    import numpy as np
    import pyarrow as pa
    from dora import Node

    wps = [tuple(p) for p in json.loads(os.environ["SIM_TOUR_WAYPOINTS"])]
    fy = os.environ.get("SIM_TOUR_FINAL_YAW_DEG")
    final_yaw = math.radians(float(fy)) if fy not in (None, "") else None
    node, pose, i, said = Node(), None, 0, False
    collisions, min_clearance = 0, None
    for ev in node:
        if ev["type"] == "STOP":
            break
        if ev["type"] != "INPUT":
            continue
        if ev["id"] == "sim_state":
            s = json.loads(bytes(ev["value"].to_numpy()).decode())
            pose = (s["x"], s["y"], s["yaw"])
            collisions = max(collisions, int(s.get("collisions") or 0))
            c = s.get("min_clearance")
            if isinstance(c, (int, float)) and (min_clearance is None or c < min_clearance):
                min_clearance = float(c)
        elif ev["id"] == "tick" and pose is not None:
            v, w, i = tour_cmd(pose, wps, i, final_yaw=final_yaw)
            node.send_output("cmd_vel", pa.array(np.frombuffer(json.dumps(
                {"linear": {"x": v, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": w}}).encode(), np.uint8)))
            if i >= done_index(wps, final_yaw) and not said:
                print("sim_tour: done, collisions %d, min_clearance %s m"
                      % (collisions, "%.3f" % min_clearance if min_clearance is not None else "nan"), flush=True)
                said = True


if __name__ == "__main__":
    main()
