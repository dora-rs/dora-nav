#!/usr/bin/env python3
"""tracer_ctl -- send one command to a running navigation dataflow's nav_command node (127.0.0.1, UDP).

  tracer_ctl.py arm | disarm | estop | release
  tracer_ctl.py goal X Y [YAW_DEG] [--id ID]
  tracer_ctl.py initialpose X Y YAW_DEG
Port: --port or env NAV_COMMAND_PORT (default 9998). Map frame metres; angles in degrees here, radians on the wire.
Arming lets the robot move as soon as a goal is active: only do it when the area is clear and you mean it.
"""
import argparse
import json
import math
import os
import socket


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["arm", "disarm", "estop", "release", "goal", "initialpose"])
    ap.add_argument("args", nargs="*", type=float)
    ap.add_argument("--id")
    ap.add_argument("--port", type=int, default=int(os.environ.get("NAV_COMMAND_PORT", "9998")))
    a = ap.parse_args()
    msg = {"cmd": a.cmd}
    if a.cmd == "goal":
        if len(a.args) not in (2, 3):
            ap.error("goal X Y [YAW_DEG]")
        msg.update(x=a.args[0], y=a.args[1])
        if len(a.args) == 3:
            msg["yaw"] = math.radians(a.args[2])
        if a.id:
            msg["id"] = a.id
    elif a.cmd == "initialpose":
        if len(a.args) != 3:
            ap.error("initialpose X Y YAW_DEG")
        msg.update(x=a.args[0], y=a.args[1], yaw=math.radians(a.args[2]))
    elif a.args:
        ap.error(f"{a.cmd} takes no numbers")
    socket.socket(socket.AF_INET, socket.SOCK_DGRAM).sendto(json.dumps(msg).encode(), ("127.0.0.1", a.port))
    print("sent", json.dumps(msg))


if __name__ == "__main__":
    main()
