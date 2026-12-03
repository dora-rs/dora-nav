#!/usr/bin/env python3
"""nav_zenoh_client -- reference remote client of Dora Nav's navigation interface v1 over Zenoh (docs/NAV_API.md
"远程传输"): queries navapi/<robot_id>/v1/cmd on the robot's nav_api_zenoh gateway. Same methods as nav_client.NavClient
(goal, cancel, estop, disarm, initialpose, status, wait_goal). Needs eclipse-zenoh (1.10.2) and, for everything but
estop / disarm, the robot's token.

    from nav_zenoh_client import ZenohNavClient
    nav = ZenohNavClient("tcp/192.168.1.208:7460", "hunter", token_file="~/.config/dora-nav/nav_api_token")
    r = nav.goal(1.0, 0.5, yaw=0.0); nav.wait_goal(r["goal_id"]); nav.estop()

CLI: nav_zenoh_client.py --connect tcp/HOST:7460 --robot ROBOT_ID [--token-file F] status | goal X Y [YAW] [--goal-id ID]
     [--wait S] | cancel [GOAL_ID] | estop | disarm | initialpose X Y YAW   (exit 0 ok, 1 refused, 2 no reply)"""
import argparse
import itertools
import json
import os
import sys
import time

TERMINAL = ("SUCCEEDED", "ABORTED", "CANCELED")


def _same_goal(gid, goal_id):
    """gid is goal_id itself or a goal_resume resend of it (<goal_id>-r<n>); as nav_command.same_goal."""
    if not isinstance(gid, str) or not gid or not goal_id:
        return False
    rest = gid[len(goal_id) + 2:]
    return gid == goal_id or (gid.startswith(goal_id + "-r") and rest.isascii() and rest.isdigit())


def _newest_of(status, goal_id):
    """The newest status of goal_id or of a resend of it: from status["recent_goals"] (newest first; a goal preempted
    between two polls is still there), else status["goal"] (a nav_command without recent_goals). None if absent."""
    st = status or {}
    for g in list(st.get("recent_goals") or []) + ([st["goal"]] if st.get("goal") else []):
        if isinstance(g, dict) and _same_goal(g.get("id"), goal_id):
            return g
    return None
OPEN = ("estop", "disarm")                       # the gateway takes these without a token


class NavApiError(Exception):
    """No reply (no gateway on that endpoint, wrong robot id) or a reply that is not JSON."""


class ZenohNavClient:
    def __init__(self, connect, robot_id, token=None, token_file=None, timeout=3.0):
        import zenoh
        if token is None and token_file:
            with open(os.path.expanduser(token_file)) as f:
                token = f.read().strip()
        self.token, self.timeout, self.key = token, timeout, "navapi/%s/v1/cmd" % robot_id
        cfg = zenoh.Config()
        cfg.insert_json5("mode", json.dumps("client"))
        cfg.insert_json5("connect/endpoints", json.dumps([connect] if isinstance(connect, str) else list(connect)))
        cfg.insert_json5("scouting/multicast/enabled", "false")
        self.session = zenoh.open(cfg)
        self._ids = itertools.count(1)

    def close(self):
        self.session.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def request(self, cmd, **fields):
        fields.setdefault("id", "z%d-%d" % (os.getpid() % 100000, next(self._ids)))
        msg = dict(fields, cmd=cmd)
        if cmd not in OPEN and self.token:
            msg["token"] = self.token
        for r in self.session.get(self.key, payload=json.dumps(msg), timeout=self.timeout):
            if r.ok is None:
                continue
            try:
                return json.loads(r.ok.payload.to_string())
            except ValueError:
                raise NavApiError("not a JSON reply")
        raise NavApiError("no reply on %s within %.1f s (%s)" % (self.key, self.timeout, cmd))

    def goal(self, x, y, yaw=None, goal_id=None):
        f = {"x": float(x), "y": float(y)}
        if yaw is not None:
            f["yaw"] = float(yaw)
        if goal_id:
            f["goal_id"] = goal_id
        return self.request("goal", **f)

    def cancel(self, goal_id=None):
        return self.request("cancel", **({"goal_id": goal_id} if goal_id else {}))

    def estop(self):
        return self.request("estop")

    def disarm(self):
        return self.request("disarm")

    def initialpose(self, x, y, yaw):
        return self.request("initialpose", x=float(x), y=float(y), yaw=float(yaw))

    def status(self):
        r = self.request("status")
        if not r.get("ok"):
            raise NavApiError("status refused: %s (%s)" % (r.get("result"), r.get("reason")))
        return r["status"]

    def wait_goal(self, goal_id, states=TERMINAL, timeout=60.0, poll_s=0.3):
        deadline = time.monotonic() + timeout
        while True:
            g = _newest_of(self.status(), goal_id)
            if g and g.get("state") in states:
                return g
            if time.monotonic() >= deadline:
                return None
            time.sleep(poll_s)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="nav_zenoh_client.py", description="Dora Nav navigation interface v1, remote")
    ap.add_argument("--connect", required=True, help="the robot's gateway endpoint, e.g. tcp/192.168.1.208:7460")
    ap.add_argument("--robot", required=True, help="the robot's robot_id")
    ap.add_argument("--token-file", default="~/.config/dora-nav/nav_api_token")
    ap.add_argument("--timeout", type=float, default=3.0)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    g = sub.add_parser("goal")
    g.add_argument("x", type=float)
    g.add_argument("y", type=float)
    g.add_argument("yaw", type=float, nargs="?")
    g.add_argument("--goal-id")
    g.add_argument("--wait", type=float, default=0.0)
    c = sub.add_parser("cancel")
    c.add_argument("goal_id", nargs="?")
    sub.add_parser("estop")
    sub.add_parser("disarm")
    i = sub.add_parser("initialpose")
    for k in ("x", "y", "yaw"):
        i.add_argument(k, type=float)
    a = ap.parse_args(argv)
    token = None
    if a.cmd not in OPEN:
        try:
            with open(os.path.expanduser(a.token_file)) as f:
                token = f.read().strip()
        except OSError as e:
            print("nav_zenoh_client.py: token file %s: %s" % (a.token_file, e.strerror), file=sys.stderr)
            return 2
    nav = ZenohNavClient(a.connect, a.robot, token=token, timeout=a.timeout)
    try:
        if a.cmd == "goal":
            r = nav.goal(a.x, a.y, a.yaw, a.goal_id)
            if r.get("ok") and a.wait > 0:
                r["final"] = nav.wait_goal(r["goal_id"], timeout=a.wait)
        elif a.cmd == "cancel":
            r = nav.cancel(a.goal_id)
        elif a.cmd == "initialpose":
            r = nav.initialpose(a.x, a.y, a.yaw)
        else:
            r = nav.request(a.cmd)
    except NavApiError as e:
        print("nav_zenoh_client.py: %s" % e, file=sys.stderr)
        return 2
    finally:
        nav.close()
    print(json.dumps(r))
    return 0 if r.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
