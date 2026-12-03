#!/usr/bin/env python3
"""sim_tour -- drives sim2d around a list of waypoints with the truth (nav modules P2, spec 12.3: a test fixture of
make_dataset.py, not navigation: no planner, no cmd_gate, no real chassis). Turns in place while the heading error is
above 0.5 rad, else drives at v and steers; a waypoint within reach_m is done; after the last one it stops and says
"sim_tour: done" once.

env    SIM_TOUR_WAYPOINTS  JSON [[x, y], ...] in the map frame
inputs tick (dora/timer/millis/50), sim_state (sim2d's truth {"x","y","yaw",...})
outputs cmd_vel {"linear": {"x"}, "angular": {"z"}}"""
import json
import math
import os

TURN_RAD = 0.5
GAIN = 2.0


def tour_cmd(pose, waypoints, i, v=0.2, w_max=0.6, reach_m=0.15):
    """(v, w, i): the command toward waypoints[i] from pose (x, y, yaw); i advances past every waypoint within
    reach_m; (0, 0, len(waypoints)) once they are all done."""
    x, y, yaw = pose
    while i < len(waypoints) and math.hypot(waypoints[i][0] - x, waypoints[i][1] - y) <= reach_m:
        i += 1
    if i >= len(waypoints):
        return 0.0, 0.0, len(waypoints)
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
    node, pose, i, said = Node(), None, 0, False
    for ev in node:
        if ev["type"] == "STOP":
            break
        if ev["type"] != "INPUT":
            continue
        if ev["id"] == "sim_state":
            s = json.loads(bytes(ev["value"].to_numpy()).decode())
            pose = (s["x"], s["y"], s["yaw"])
        elif ev["id"] == "tick" and pose is not None:
            v, w, i = tour_cmd(pose, wps, i)
            node.send_output("cmd_vel", pa.array(np.frombuffer(json.dumps(
                {"linear": {"x": v, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": w}}).encode(), np.uint8)))
            if i >= len(wps) and not said:
                print("sim_tour: done", flush=True)
                said = True


if __name__ == "__main__":
    main()
