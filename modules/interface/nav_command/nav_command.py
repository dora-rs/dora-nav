"""nav_command -- the entry for commands into a navigation dataflow (Plan 7 M5; design §4.5: arm comes only from a
person), and since 2026-11-29 the server of the navigation interface v1 (docs/NAV_API.md).

Two loopback UDP ports (127.0.0.1 only: nothing off the robot reaches them). Each datagram is one JSON request; on
every `tick` input the pending ones are handled, their messages sent into the dataflow, and the sender gets one reply
datagram. No reply = not delivered (tools/tracer_ctl.py says so).
  operator port ${NAV_COMMAND_PORT:-9998}  every command, arm and release included (people at the robot, tracer_ctl,
                                           run.py live, the Studio bridge's forward). Replies keep the old
                                           {"ok", "outputs"} and add the v1 fields
  app port      ${NAV_API_PORT:-9999}      the navigation interface for applications: arm and release are refused
                                           (not_allowed), a goal only while the gate is armed with no e-stop
                                           (not_armed / estop_active / gate_unknown); "off" disables it
Requests and their messages:
  {"cmd":"arm"} / {"cmd":"disarm"}             -> arm      {"arm": true / false}
  {"cmd":"estop"} / {"cmd":"release"}          -> estop    {"estop": true / false}
  {"cmd":"goal","x","y","yaw"?,"goal_id"?,"id"?} -> goal   {"id","source":"user","x","y","yaw"?}   (yaw in rad; the goal
                                                  id is goal_id, else the request id, else generated)
  {"cmd":"initialpose","x","y","yaw"}          -> initialpose {"header":{"timestamp","frame_id":"map"},"pose":{...},
                                                              "source":"manual"}  (loc_refine / hdl / loc_trust format)
  {"cmd":"cancel","goal_id"?}                  -> cancel_request {"reason":"user","goal_id"?} (cmd_gate cancels the
                                                  goal, reason "user", and stays armed)
  {"cmd":"status"}                             -> nothing; the reply carries "status" (StatusCache.snapshot)
Reply: {"v":1,"id":<the request's id>,"cmd","result":"ok"|"not_allowed"|"not_armed"|"estop_active"|"gate_unknown"|
"not_active"|"bad_request","reason","ok":result=="ok"} (+ "goal_id" for an accepted goal, "status" for status, and on the
operator port "outputs"). Anything that is not a valid request is counted, dropped and answered bad_request.

Inputs feeding the status (all optional; a flow without one reports that part null and stale): goal_status
(pure_pursuit), pose (pose_fuser/map_base), trust (loc_trust/status), gate (cmd_gate/state), chassis (the chassis node's
state); tick drives the sockets. NAV_ROBOT_ID names the robot in the status.
"""
import json
import math
import os
import re
import socket
import time

API_VERSION = 1
OPERATOR, APP = "operator", "app"
APP_REFUSED = ("arm", "release")          # arming and releasing the e-stop stay with the people at the robot
STALE_S = 2.0                             # a status part older than this is listed in "stale"
PARTS = ("goal", "pose", "localization", "gate", "chassis")
INPUT_PART = {"goal_status": "goal", "pose": "pose", "trust": "localization", "gate": "gate", "chassis": "chassis"}
REQ_ID_RE = re.compile(r"[A-Za-z0-9_-]{1,64}")
RESEND_RE = re.compile(r"-r\d+$")         # goal_resume resends a goal as <id>-r<n>


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def parse_command(raw):
    """One datagram -> [(output_id, payload)], [] when it is not a valid command (status included: it sends nothing).
    Never raises: one hostile datagram (a 400-digit number, deep nesting ...) must not take the command channel --
    disarm and estop -- down."""
    try:
        req = _request(raw)
        return _outputs(req) if req is not None else []
    except Exception:
        return []


def _request(raw):
    """The request dict, or None when it is not a valid request."""
    c = json.loads(raw)
    if not isinstance(c, dict) or not isinstance(c.get("cmd"), str):
        return None
    k = c["cmd"]
    if k in ("arm", "disarm", "estop", "release", "status"):
        return c
    if k == "goal":
        if not (_num(c.get("x")) and _num(c.get("y"))) or ("yaw" in c and not _num(c["yaw"])):
            return None
        return c
    if k == "initialpose":
        return c if (_num(c.get("x")) and _num(c.get("y")) and _num(c.get("yaw"))) else None
    if k == "cancel":
        gid = c.get("goal_id")
        return c if gid is None or (isinstance(gid, str) and gid) else None
    return None


def _goal_id(c):
    gid = c.get("goal_id") or c.get("id")
    return str(gid) if gid else f"g{int(time.time() * 1000) % 100000000}"


def _outputs(c):
    """The dataflow messages of a valid request."""
    k = c["cmd"]
    if k in ("arm", "disarm"):
        return [("arm", {"arm": k == "arm"})]
    if k in ("estop", "release"):
        return [("estop", {"estop": k == "estop"})]
    if k == "goal":
        g = {"id": _goal_id(c), "source": "user", "x": float(c["x"]), "y": float(c["y"])}
        if "yaw" in c:
            g["yaw"] = float(c["yaw"])
        return [("goal", g)]
    if k == "initialpose":
        y = float(c["yaw"])
        return [("initialpose", {"header": {"timestamp": time.time(), "frame_id": "map"},
                                 "pose": {"position": {"x": float(c["x"]), "y": float(c["y"]), "z": 0.0},
                                          "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(y / 2), "w": math.cos(y / 2)}},
                                 "source": "manual"})]
    if k == "cancel":
        out = {"reason": "user"}
        if c.get("goal_id"):
            out["goal_id"] = c["goal_id"]
        return [("cancel_request", out)]
    return []                                  # status


# --- the status ---------------------------------------------------------------------------------------------------

def _yaw(q):
    return math.atan2(2.0 * (q["w"] * q["z"] + q["x"] * q["y"]), 1.0 - 2.0 * (q["y"] ** 2 + q["z"] ** 2))


class StatusCache:
    """The latest value of each status part with its receive time (one monotonic clock)."""

    def __init__(self, robot_id=None):
        self.robot_id = robot_id
        self.parts = {}                        # part -> (value, t)

    def on_input(self, input_id, msg, t):
        """One dataflow message (decoded JSON). Unknown inputs and malformed messages are ignored."""
        part = INPUT_PART.get(input_id)
        if part is None or not isinstance(msg, dict):
            return
        try:
            if part == "goal":
                v = {"id": str(msg["id"]), "state": str(msg["state"]), "reason": str(msg.get("reason") or "")}
            elif part == "pose":
                p, q = msg["pose"]["position"], msg["pose"]["orientation"]
                v = {"x": float(p["x"]), "y": float(p["y"]), "yaw": _yaw(q),
                     "frame": (msg.get("header") or {}).get("frame_id") or "map"}
            elif part == "localization":
                v = {"status": int(msg["status"]), "reason": str(msg.get("reason") or "")}
            elif part == "gate":
                v = {"armed": bool(msg["armed"]), "estop": bool(msg.get("estop", False)),
                     "reason": str(msg.get("reason") or "")}
            else:
                if not isinstance(msg.get("armed"), bool):
                    return
                v = dict(msg)
        except (KeyError, TypeError, ValueError):
            return
        self.parts[part] = (v, t)

    def part(self, name, t):
        """(value, age_s) or (None, None)."""
        if name not in self.parts:
            return None, None
        v, t0 = self.parts[name]
        return v, max(0.0, t - t0)

    def snapshot(self, t, wall=None):
        out = {"robot_id": self.robot_id, "time": time.time() if wall is None else wall, "stale": []}
        for name in PARTS:
            v, age = self.part(name, t)
            if v is None:
                out[name] = None
                if name != "goal":             # no goal yet is not stale, just none
                    out["stale"].append(name)
                continue
            out[name] = dict(v, age_s=round(age, 3))
            if name != "goal" and age > STALE_S:
                out["stale"].append(name)
        return out

    def goal_refusal(self, t):
        """(result, reason) refusing an application's goal, or None when the gate takes it: armed, no e-stop, fresh."""
        gate, age = self.part("gate", t)
        if gate is None or age > STALE_S:
            return "gate_unknown", "no fresh safety gate state (%s)" % ("never received" if gate is None
                                                                         else "%.1f s old" % age)
        if gate["estop"]:
            return "estop_active", "the e-stop is latched: a person at the robot must release it"
        if not gate["armed"]:
            return "not_armed", "the gate is not armed: a person at the robot must arm it"
        return None

    def active_goal(self, t):
        goal, _ = self.part("goal", t)
        return goal if goal is not None and goal["state"] == "ACTIVE" else None


# --- requests -------------------------------------------------------------------------------------------------------

def handle(raw, kind, cache, t):
    """One datagram from port kind (OPERATOR / APP): ([(output_id, payload)], reply dict). Never raises."""
    try:
        c = _request(raw)
    except Exception:
        c = None
    if c is None:
        rid = None
        try:
            d = json.loads(raw)
            rid = d.get("id") if isinstance(d, dict) else None
        except Exception:
            pass
        return [], _reply(rid, None, "bad_request", "not a valid request (docs/NAV_API.md)", kind, [])
    rid, k = c.get("id"), c["cmd"]
    if kind == APP:
        if k in APP_REFUSED:
            return [], _reply(rid, k, "not_allowed", "%s is for the people at the robot (operator port)" % k, kind, [])
        if k == "goal":
            refusal = cache.goal_refusal(t) if cache is not None else ("gate_unknown", "no status")
            if refusal:
                return [], _reply(rid, k, refusal[0], refusal[1], kind, [])
    if k == "cancel" and c.get("goal_id") and cache is not None:
        active = cache.active_goal(t)
        if active is None or RESEND_RE.sub("", active["id"]) != c["goal_id"]:
            return [], _reply(rid, k, "not_active", "goal %s is not the active goal (%s)"
                              % (c["goal_id"], active["id"] if active else "none active"), kind, [])
    outs = _outputs(c)
    reply = _reply(rid, k, "ok", "", kind, [o for o, _ in outs])
    if k == "goal":
        reply["goal_id"] = outs[0][1]["id"]
    if k == "status":
        reply["status"] = cache.snapshot(t) if cache is not None else None
    return outs, reply


def _reply(rid, cmd, result, reason, kind, outputs):
    r = {"v": API_VERSION, "id": rid if isinstance(rid, str) and REQ_ID_RE.fullmatch(rid) else None,
         "cmd": cmd[:32] if isinstance(cmd, str) else None, "result": result, "reason": reason, "ok": result == "ok"}
    if kind == OPERATOR:
        r["outputs"] = outputs                 # the old reply's field (tools/tracer_ctl.py, the Studio bridge)
    return r


def make_socket(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", port))
    s.setblocking(False)
    return s


def drain(sock, emit, on_bad=None, kind=OPERATOR, cache=None, now=time.monotonic):
    """Read every pending datagram: emit(out, payload) for each message its request sends, then reply to its sender.
    If emit raises, the exception propagates before the reply (an undelivered command is never acknowledged)."""
    while True:
        try:
            raw, addr = sock.recvfrom(4096)
        except BlockingIOError:
            return
        outs, reply = handle(raw, kind, cache, now())
        for out, payload in outs:
            emit(out, payload)
        if reply["result"] == "bad_request" and on_bad:
            on_bad(raw)
        try:
            sock.sendto(json.dumps(reply).encode(), addr)
        except OSError:
            pass


def _decode(value):
    try:
        b = bytes(value.to_numpy(zero_copy_only=False))
        return json.loads(b.decode("utf-8")) if b else None
    except Exception:
        return None


def main():
    import numpy as np
    import pyarrow as pa
    from dora import Node
    port = int(os.environ.get("NAV_COMMAND_PORT", "9998"))
    app_port = os.environ.get("NAV_API_PORT", "9999")
    sock = make_socket(port)
    app = make_socket(int(app_port)) if app_port.lower() != "off" else None
    cache = StatusCache(os.environ.get("NAV_ROBOT_ID") or None)
    node = Node()
    bad = [0]
    print(f"nav_command: operator port 127.0.0.1:{port}, navigation interface v{API_VERSION} "
          + (f"on 127.0.0.1:{app_port}" if app else "off"), flush=True)

    def emit(out, payload):
        node.send_output(out, pa.array(np.frombuffer(json.dumps(payload).encode(), np.uint8)))
        print(f"nav_command: {out} {json.dumps(payload)[:160]}", flush=True)

    def on_bad(raw):
        bad[0] += 1
        print(f"nav_command: dropped a bad command ({bad[0]} so far): {raw[:120]!r}", flush=True)

    for ev in node:
        if ev["type"] != "INPUT":
            continue
        if ev["id"] == "tick":
            drain(sock, emit, on_bad, OPERATOR, cache)
            if app is not None:
                drain(app, emit, on_bad, APP, cache)
        else:
            cache.on_input(ev["id"], _decode(ev["value"]), time.monotonic())


if __name__ == "__main__":
    main()
