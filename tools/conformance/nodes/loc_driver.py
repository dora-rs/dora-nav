#!/usr/bin/env python3
"""loc_driver -- sends initial poses at planned times (L1-loc, nav modules P2): what a person does with nav_ctl
initialpose, in the format of nav_command's initialpose (initialpose/v1, source "l1loc").

env    LOC_DRIVER_PLAN  JSON [{"t": seconds after this node started, "pose": [x, y, yaw_rad], "kind": optional label}, ...]
inputs tick (dora/timer/millis/50)
outputs initialpose"""
import json
import math
import os
import time


def message(pose, now):
    x, y, yaw = pose
    return {"header": {"timestamp": now, "frame_id": "map"},
            "pose": {"position": {"x": float(x), "y": float(y), "z": 0.0},
                     "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)}},
            "source": "l1loc"}


def main():
    import numpy as np
    import pyarrow as pa
    from dora import Node

    plan = sorted(json.loads(os.environ["LOC_DRIVER_PLAN"]), key=lambda p: p["t"])
    node, t0 = Node(), time.monotonic()
    for ev in node:
        if ev["type"] == "STOP":
            break
        if ev["type"] == "INPUT" and ev["id"] == "tick":
            while plan and time.monotonic() - t0 >= plan[0]["t"]:
                p = plan.pop(0)
                node.send_output("initialpose", pa.array(np.frombuffer(
                    json.dumps(message(p["pose"], time.time())).encode(), np.uint8)))
                print("loc_driver: initialpose %s%s" % (p.get("kind", "") + " " if p.get("kind") else "", p["pose"]),
                      flush=True)


if __name__ == "__main__":
    main()
