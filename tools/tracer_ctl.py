#!/usr/bin/env python3
"""tracer_ctl -- send one command to a running navigation dataflow's nav_command node (127.0.0.1, UDP).

  tracer_ctl.py arm | disarm | estop | release
  tracer_ctl.py goal X Y [YAW_DEG] [--id ID]
  tracer_ctl.py initialpose X Y YAW_DEG
  tracer_ctl.py cancel [--id GOAL_ID]   cancel the active goal (stays armed; docs/NAV_API.md)
  tracer_ctl.py status                  print the navigation status (goal, pose, localization, gate, chassis)
Applications use the navigation interface's application port instead (tools/nav_api/nav_client.py, docs/NAV_API.md).
Port: --port or env NAV_COMMAND_PORT (default 9998). Map frame metres; angles in degrees here, radians on the wire.
Arming lets the robot move as soon as a goal is active: only do it when the area is clear and you mean it.
nav_command replies once the command is in the dataflow; without a reply within --timeout this exits 2 and says the
command was NOT confirmed (dataflow not running?) -- to stop the robot then, use the remote.
"""
import argparse
import json
import math
import os
import socket
import sys


def send_command(msg, port, timeout=1.0):
    """Send one command to nav_command on 127.0.0.1:port; its reply (dict), or None if none came within timeout."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(("127.0.0.1", 0))
        s.settimeout(timeout)
        s.sendto(json.dumps(msg).encode(), ("127.0.0.1", port))
        try:
            return json.loads(s.recv(4096))
        except (OSError, ValueError):  # timeout, port unreachable, garbage
            return None
    finally:
        s.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["arm", "disarm", "estop", "release", "goal", "initialpose", "cancel", "status"])
    ap.add_argument("args", nargs="*", type=float)
    ap.add_argument("--id")
    ap.add_argument("--port", type=int, default=int(os.environ.get("NAV_COMMAND_PORT", "9998")))
    ap.add_argument("--timeout", type=float, default=1.0, help="seconds to wait for nav_command's reply (default 1.0)")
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
    elif a.cmd == "cancel" and a.id:
        msg["goal_id"] = a.id
    reply = send_command(msg, a.port, a.timeout)
    if reply is None:
        print(f"NOT CONFIRMED: no reply from nav_command on 127.0.0.1:{a.port} within {a.timeout} s (is the dataflow "
              f"running?) -- {json.dumps(msg)}" + ("\n  To stop the robot now, use the remote." if a.cmd in ("estop", "disarm") else ""))
        sys.exit(2)
    if not reply.get("ok"):
        print(f"REJECTED by nav_command: {json.dumps(msg)}")
        sys.exit(1)
    if a.cmd == "status":
        print(json.dumps(reply.get("status"), indent=1))
        return
    print("ok", json.dumps(msg), "->", ", ".join(reply.get("outputs", [])))


if __name__ == "__main__":
    main()
