#!/usr/bin/env python3
"""scenario_recorder -- the scenario runs (conflib/scenario_suite.py): logs what the sim stack does, sends nothing.

Run by dora with the daemon's python (the venv); the conformance tool never imports it. Every line has "t" =
time.time() (wall clock, the same clock as Dora's node log time stamps), "id" = the input and "msg" = the decoded JSON
message; map_base is reduced to {x, y, yaw} (the published pose, with the sim's pose_error), sim_state is kept whole
(the truth), path whole (goal_id, poses with dir), goal_status and gate_cmd whole.

env    RECORDER_LOG  JSON-lines log
inputs sim_state (sim2d), map_base (sim2d), path (the global planner), goal_status (pure_pursuit), gate_cmd
       (cmd_gate/cmd_vel), gate_state (cmd_gate/state)"""
import json
import math
import os
import time

from dora import Node


def decode(value):
    raw = bytes(value.to_numpy())
    try:
        return json.loads(raw) if raw else None
    except ValueError:
        return {"_raw": raw[:200].decode("utf-8", "replace")}


def pose_of(msg):
    p, q = msg["pose"]["position"], msg["pose"]["orientation"]
    yaw = math.atan2(2.0 * (q["w"] * q["z"] + q["x"] * q["y"]), 1.0 - 2.0 * (q["y"] ** 2 + q["z"] ** 2))
    return {"x": p["x"], "y": p["y"], "yaw": yaw}


def main():
    log = open(os.environ["RECORDER_LOG"], "w", buffering=1)
    node = Node()
    log.write(json.dumps({"t": time.time(), "id": "start", "msg": None}) + "\n")
    for ev in node:
        if ev["type"] != "INPUT":
            continue
        t = time.time()
        msg = decode(ev["value"])
        if ev["id"] == "map_base" and isinstance(msg, dict):
            try:
                msg = pose_of(msg)
            except (KeyError, TypeError):
                pass
        log.write(json.dumps({"t": t, "id": ev["id"], "msg": msg}) + "\n")
    log.close()


if __name__ == "__main__":
    main()
