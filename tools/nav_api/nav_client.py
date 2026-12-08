#!/usr/bin/env python3
"""nav_client -- reference client of Dora Nav's navigation interface v1 (docs/NAV_API.md), standard library only.

Talks to nav_command's application port (loopback UDP, default 9999): goal, cancel, estop, disarm, status,
initialpose, capabilities (nav_api 1.5). arm and release are refused there (not_allowed): they belong to the people at the robot (operator port
9998, tools/nav_ctl.py). No dora import: an application can use it from any process or any dora version.

    from nav_client import NavClient
    nav = NavClient()                                   # 127.0.0.1:9999
    r = nav.goal(1.0, 0.5, yaw=0.0)                      # r["result"]: ok / not_armed / estop_active / gate_unknown
    final = nav.wait_goal(r["goal_id"], timeout=60)      # the goal's status when it ended (or None on timeout)
    nav.cancel(r["goal_id"]); nav.estop(); nav.status()
    caps = nav.capabilities()                            # api, version, instance_id, config_sha256, limits, ...

CLI: nav_client.py [--port P] status | capabilities | goal X Y [YAW] [--goal-id ID] [--wait S] | cancel [GOAL_ID] |
     estop | disarm | initialpose X Y YAW   (prints the reply JSON; exit 0 ok, 1 refused, 2 no reply)"""
import argparse
import itertools
import json
import os
import socket
import sys
import time

DEFAULT_PORT = 9999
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


class NavApiError(Exception):
    """No reply from nav_command (not running, wrong port), or a reply that is not JSON."""


class NavClient:
    def __init__(self, port=None, host="127.0.0.1", timeout=1.0):
        self.addr = (host, int(port if port is not None else os.environ.get("NAV_API_PORT", DEFAULT_PORT)))
        self.timeout = timeout
        self._ids = itertools.count(1)
        self._prefix = "c%d" % (os.getpid() % 100000)

    def request(self, cmd, **fields):
        """One request; the reply dict. NavApiError when nothing answers within the timeout."""
        rid = fields.pop("id", None) or "%s-%d" % (self._prefix, next(self._ids))
        msg = dict(fields, cmd=cmd, id=rid)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.settimeout(self.timeout)
            s.sendto(json.dumps(msg).encode(), self.addr)
            deadline = time.monotonic() + self.timeout
            while True:
                try:
                    raw = s.recv(65536)
                except socket.timeout:
                    raise NavApiError("no reply from nav_command on %s:%d within %.1f s (%s)"
                                      % (self.addr[0], self.addr[1], self.timeout, cmd))
                try:
                    reply = json.loads(raw)
                except ValueError:
                    raise NavApiError("not a JSON reply: %r" % raw[:80])
                if reply.get("id") in (rid, None) or time.monotonic() >= deadline:
                    return reply
        finally:
            s.close()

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
        """The status dict (docs/NAV_API.md "状态"). NavApiError on no reply."""
        r = self.request("status")
        if not r.get("ok"):
            raise NavApiError("status refused: %s" % r)
        return r["status"]

    def capabilities(self):
        """The capabilities dict (docs/NAV_API.md "能力", nav_api 1.5). NavApiError on no reply, or when the server
        refuses it (a nav_command older than 1.5 answers bad_request)."""
        r = self.request("capabilities")
        if not r.get("ok") or not isinstance(r.get("capabilities"), dict):
            raise NavApiError("capabilities refused: %s (%s)" % (r.get("result"), r.get("reason")))
        return r["capabilities"]

    def wait_goal(self, goal_id, states=TERMINAL, timeout=60.0, poll_s=0.2):
        """Poll the status until the goal (or a goal_resume resend <goal_id>-r<n>), as its newest status says, is in
        one of states; that status dict, or None on timeout. A goal preempted between two polls is found in the
        status's recent_goals."""
        deadline = time.monotonic() + timeout
        while True:
            g = _newest_of(self.status(), goal_id)
            if g and g.get("state") in states:
                return g
            if time.monotonic() >= deadline:
                return None
            time.sleep(poll_s)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="nav_client.py", description="Dora Nav navigation interface v1 client")
    ap.add_argument("--port", type=int, default=None, help="application port (default $NAV_API_PORT or 9999)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    sub.add_parser("capabilities")
    g = sub.add_parser("goal")
    g.add_argument("x", type=float)
    g.add_argument("y", type=float)
    g.add_argument("yaw", type=float, nargs="?")
    g.add_argument("--goal-id")
    g.add_argument("--wait", type=float, default=0.0, help="then wait up to WAIT s for the goal to end")
    c = sub.add_parser("cancel")
    c.add_argument("goal_id", nargs="?")
    sub.add_parser("estop")
    sub.add_parser("disarm")
    i = sub.add_parser("initialpose")
    for k in ("x", "y", "yaw"):
        i.add_argument(k, type=float)
    a = ap.parse_args(argv)
    nav = NavClient(a.port)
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
        print("nav_client.py: %s" % e, file=sys.stderr)
        return 2
    print(json.dumps(r))
    return 0 if r.get("ok") else 1


if __name__ == "__main__":
    sys.exit(main())
