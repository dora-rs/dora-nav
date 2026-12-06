"""nav_command -- the entry for commands into a navigation dataflow (Plan 7 M5; design §4.5: arm comes only from a
person), and since 2026-11-29 the server of the navigation interface v1 (docs/NAV_API.md).

Two loopback UDP ports (127.0.0.1 only: nothing off the robot reaches them). Each datagram is one JSON request; on
every `tick` input the pending ones are handled, their messages sent into the dataflow, and the sender gets one reply
datagram. No reply = not delivered (tools/nav_ctl.py says so).
  operator port ${NAV_COMMAND_PORT:-9998}  every command, arm and release included (people at the robot, nav_ctl,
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
                                                  goal, reason "user", and stays armed; with a goal_id, the gate's
                                                  cancel carries it and the controller, the planners and goal_resume
                                                  act on it only while their goal is that goal or a resend of it)
  {"cmd":"status"}                             -> nothing; the reply carries "status" (StatusCache.snapshot: the
                                                  latest goal, and the last RECENT_GOALS goals newest first)
  {"cmd":"capabilities"}                       -> nothing; the reply carries "capabilities" (nav_api 1.5, read-only,
                                                  both ports, execution mode included: build_capabilities). Limits
                                                  from ${NAV_CAPABILITIES_CONFIG} (a JSON file), null without it
Reply: {"v":1,"id":<the request's id>,"cmd","result":"ok"|"not_allowed"|"not_armed"|"estop_active"|"gate_unknown"|
"not_active"|"bad_request","reason","ok":result=="ok"} (+ "goal_id" for an accepted goal, "status" for status, and on the
operator port "outputs"). Anything that is not a valid request is counted, dropped and answered bad_request.

Inputs feeding the status (all optional; a flow without one reports that part null and stale): goal_status
(pure_pursuit), pose (pose_fuser/map_base), trust (loc_trust/status), gate (cmd_gate/state), chassis (the chassis node's
state); tick drives the sockets. NAV_ROBOT_ID names the robot in the status.
"""
import collections
import copy
import hashlib
import json
import math
import os
import re
import socket
import time
import uuid

API_VERSION = 1
NAV_API = "nav_api"
NAV_API_VERSION = "1.5"                   # contracts/versions.yaml nav_api; the reply envelope stays "v": 1
OPERATOR, APP = "operator", "app"
APP_REFUSED = ("arm", "release")          # arming and releasing the e-stop stay with the people at the robot
STALE_S = 2.0                             # a status part older than this is listed in "stale"
PARTS = ("goal", "pose", "localization", "gate", "chassis")
INPUT_PART = {"goal_status": "goal", "pose": "pose", "trust": "localization", "gate": "gate", "chassis": "chassis"}
REQ_ID_RE = re.compile(r"[A-Za-z0-9_-]{1,64}")
RECENT_GOALS = 8                          # goals kept in the status (a preempted goal's end outlives its successor)


def same_goal(gid, goal_id):
    """gid (a goal_status id) is goal_id itself or a goal_resume resend of it, <goal_id>-r<n>. A user's own id may
    end in -r<n> too ("dock-r2"): it matches itself exactly."""
    if not isinstance(gid, str) or not isinstance(goal_id, str) or not gid or not goal_id:
        return False
    if gid == goal_id:
        return True
    rest = gid[len(goal_id) + 2:]
    return gid.startswith(goal_id + "-r") and rest.isascii() and rest.isdigit()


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
    if k in ("arm", "disarm", "estop", "release", "status", "capabilities"):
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
        self.goals = collections.OrderedDict()  # goal id -> (its latest status, t), the last updated last
        self.rc_reported = False               # a chassis state carried a boolean rc (CHASSIS_CONTRACT 1.1)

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
                if isinstance(msg.get("rc"), bool):
                    self.rc_reported = True
        except (KeyError, TypeError, ValueError):
            return
        self.parts[part] = (v, t)
        if part == "goal":
            self.goals.pop(v["id"], None)
            self.goals[v["id"]] = (v, t)
            while len(self.goals) > RECENT_GOALS:
                self.goals.popitem(last=False)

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
        out["recent_goals"] = [dict(v, age_s=round(max(0.0, t - t0), 3)) for v, t0 in reversed(self.goals.values())]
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

    def rc_capability(self):
        """capabilities "rc": True once the chassis reported a boolean rc, False while its states carry none, None
        before any chassis state. A driver leaves rc out until it knows the mode, so one report is enough."""
        if self.rc_reported:
            return True
        return False if "chassis" in self.parts else None


# --- capabilities (nav_api 1.5) -----------------------------------------------------------------------------------

LIMIT_KEYS = ("max_linear", "max_angular", "max_reverse")
CAPABILITY_UNITS = {"position": "m", "angle": "rad", "linear_speed": "m/s", "angular_speed": "rad/s"}
HASHED = ("robot", "resources", "commands", "limits", "frames", "units")   # the configuration the server acts on
_GOAL = {"x": "number, m, map frame, required", "y": "number, m, map frame, required",
         "yaw": "number, rad, optional (no final heading without it)",
         "goal_id": "string, optional (default the request id, else generated)"}
_POSE = {"x": "number, m, map frame, required", "y": "number, m, map frame, required",
         "yaw": "number, rad, required"}


def _canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False).encode()


def config_sha256(capabilities):
    """Lowercase hex SHA-256 of the canonical JSON of the HASHED fields: the same across restarts while the
    configuration stays the same; the port numbers, instance_id and the observed rc are not part of it."""
    return hashlib.sha256(_canonical({k: capabilities[k] for k in HASHED})).hexdigest()


def _strict_json(raw):
    def reject(value):
        raise ValueError("non-finite JSON number")
    return json.loads(raw, object_pairs_hook=_unique_pairs, parse_constant=reject)


def load_capabilities_config(path):
    """${NAV_CAPABILITIES_CONFIG}: {"limits": {"max_linear", "max_angular", "max_reverse"}} in m/s and rad/s, the
    robot profile's kinematics. ValueError on anything else: a wrong advertised limit is worse than none."""
    with open(path, "rb") as f:
        config = _strict_json(f.read())
    if not isinstance(config, dict) or set(config) != {"limits"}:
        raise ValueError("capabilities config: exactly {\"limits\"}")
    limits = config["limits"]
    if not isinstance(limits, dict) or set(limits) != set(LIMIT_KEYS):
        raise ValueError("capabilities limits: exactly %s" % ", ".join(LIMIT_KEYS))
    for k in LIMIT_KEYS:
        if not _num(limits[k]) or limits[k] < 0 or (k != "max_reverse" and limits[k] == 0):
            raise ValueError("capabilities limits: %s must be a finite number %s" % (k, ">= 0" if k == "max_reverse"
                                                                                       else "> 0"))
    if limits["max_reverse"] > limits["max_linear"]:
        raise ValueError("capabilities limits: max_reverse must be <= max_linear")
    return config


def build_capabilities(robot, instance_id, *, operator_port, app_port, config=None, execution_mode=False,
                       operator_resets=False):
    """The capabilities of this server (docs/NAV_API.md "能力"), without the observed "rc" (handle adds it).
    app_port None = the app port is off; execution_mode = only status / disarm / estop (and the operator reset with
    operator_resets) are accepted; operator_resets = initialpose is a sequenced reset from the operator port."""
    both = ["app", "operator"] if app_port is not None else ["operator"]
    operator = ["operator"]
    commands = {"status": {"ports": both, "params": {}},
                "capabilities": {"ports": both, "params": {}},
                "estop": {"ports": both, "params": {}},
                "disarm": {"ports": both, "params": {}}}
    if not execution_mode:
        commands.update({"goal": {"ports": both, "params": dict(_GOAL)},
                         "cancel": {"ports": both, "params": {"goal_id": "string, optional: cancel only while it is "
                                                                         "the active goal (or a resend of it)"}},
                         "arm": {"ports": operator, "params": {}},
                         "release": {"ports": operator, "params": {}}})
    if operator_resets:
        commands["initialpose"] = {"ports": operator, "params": dict(_POSE, request_ref=(
            "object, required: {source_id, source_instance, seq}; source_id/source_instance name a producer bound "
            "in the reset policy, seq is a canonical uint64 decimal string, strictly increasing per producer; "
            "a retry with the same object and pose returns the same reset"))}
    elif not execution_mode:
        commands["initialpose"] = {"ports": both, "params": dict(_POSE)}
    if config is None:
        limits = dict.fromkeys(LIMIT_KEYS + ("reverse",))
    else:
        limits = {k: float(config["limits"][k]) for k in LIMIT_KEYS}
        limits["reverse"] = limits["max_reverse"] > 0
    out = {"api": NAV_API, "version": NAV_API_VERSION, "robot": robot, "instance_id": str(instance_id),
           "resources": ["base"], "commands": commands, "limits": limits, "frames": ["map"],
           "units": dict(CAPABILITY_UNITS), "ports": {"operator": operator_port, "app": app_port}}
    out["config_sha256"] = config_sha256(out)
    return out


def observed_capabilities(capabilities, cache):
    """A reply's capabilities: a copy of the configured ones plus the observed "rc"."""
    out = copy.deepcopy(capabilities)
    out["rc"] = cache.rc_capability() if cache is not None else None
    return out


# --- requests -------------------------------------------------------------------------------------------------------

def handle(raw, kind, cache, t, *, execution_mode=False, localization_resets=None, capabilities=None):
    """One datagram from port kind (OPERATOR / APP): ([(output_id, payload)], reply dict). Never raises.
    capabilities: build_capabilities' result, answered to "capabilities" (bad_request without it)."""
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
    if k == "initialpose" and localization_resets is not None:
        if kind != OPERATOR:return [],_reply(rid,k,"not_allowed","operator reset only",kind,[])
        try:
            pose=_outputs(c)[0][1]
            # Reset is a control event, not a sensor observation. Stable content
            # makes retry identity independent of the wall-clock receive time.
            pose["header"]["timestamp"]=0.0
            canonical=localization_resets.accept_manual(c["request_ref"],pose)
            broadcast=localization_resets.take_broadcast()
            outputs=[("initialpose",broadcast)] if broadcast is not None else []
            reply=_reply(rid,k,"ok","",kind,[port for port,_ in outputs]);reply["reset_ref"]=canonical["reset_ref"]
            return outputs,reply
        except (ValueError,KeyError,TypeError,OverflowError):return [],_reply(rid,k,"bad_request","invalid localization reset",kind,[])
    if k == "capabilities":                    # read-only: both ports, execution mode included, no dataflow message
        if capabilities is None:
            return [], _reply(rid, k, "bad_request", "capabilities not configured", kind, [])
        reply = _reply(rid, k, "ok", "", kind, [])
        reply["capabilities"] = observed_capabilities(capabilities, cache)
        return [], reply
    if execution_mode and k not in ("status", "disarm", "estop"):
        return [], _reply(rid, k, "not_allowed", "execution profile requires its private gateway interface", kind, [])
    if kind == APP:
        if k in APP_REFUSED:
            return [], _reply(rid, k, "not_allowed", "%s is for the people at the robot (operator port)" % k, kind, [])
        if k == "goal":
            refusal = cache.goal_refusal(t) if cache is not None else ("gate_unknown", "no status")
            if refusal:
                return [], _reply(rid, k, refusal[0], refusal[1], kind, [])
    if k == "cancel" and c.get("goal_id") and cache is not None:
        active = cache.active_goal(t)
        if active is None or not same_goal(active["id"], c["goal_id"]):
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
        r["outputs"] = outputs                 # the old reply's field (tools/nav_ctl.py, the Studio bridge)
    return r


def handle_execution(raw, journal, *, token, now_ns, allow_control=False):
    """Private Nav endpoint; only the local gateway credential may submit.

    Gate observations are deliberately absent from this API. The journal is fed
    those through its trusted dataflow input. A reply isn't physical stop proof.
    """
    import hmac
    from execution_journal import ident, uint, execution_identity
    rid = None
    try:
        if not isinstance(raw, (bytes, str)) or len(raw) > 65507:
            raise ValueError("execution frame bound exceeded")
        def unique(pairs):
            value = {}
            for key, item in pairs:
                if key in value: raise ValueError("duplicate execution field")
                value[key] = item
            return value
        def reject_constant(value): raise ValueError("non-finite JSON number")
        request = json.loads(raw, object_pairs_hook=unique, parse_constant=reject_constant)
        if not isinstance(request, dict) or set(request) != {"v", "id", "token", "op", "params"}:
            raise ValueError("invalid execution envelope")
        rid = ident(request["id"])
        if request["v"] != "nav-exec/1" or not isinstance(request["params"], dict):
            raise ValueError("unsupported execution version/parameters")
        if not token or not isinstance(request["token"], str) or not hmac.compare_digest(token, request["token"]):
            raise ValueError("unauthorized")
        op, params = request["op"], request["params"]
        # Production provider binds all operations, including reset/read, to one
        # process instance. Never route a delayed packet into a restarted Nav.
        if "_backend_instance" in params:
            if params.pop("_backend_instance") != journal.backend_instance:
                raise ValueError("execution instance mismatch")
        outputs = []
        if op == "describe" and not params:
            value = dict(robot_id=journal.robot_id, resource=journal.resource, boot_id=journal.boot_id,
                         backend_instance=journal.backend_instance, control_epoch=str(journal.epoch),
                         armed=journal.armed, operations=["describe", "dispatch", "lookup", "cancel", "read_state"]+(["renew","retire","revoke","rearm","state","evidence"] if allow_control else []),
                         max_goals=journal.max_goals)
            if journal.source_protocol:value["source_protocol"]=journal.source_protocol
        elif op == "read_state" and not params:
            value=journal.read_state()
        elif op == "dispatch" and set(params) == {"goal"}:
            outputs, value = journal.dispatch(params["goal"], now_ns=now_ns)
            if journal.source_protocol:value=journal.source_lookup(params["goal"]["id"])
        elif op == "lookup" and set(params) == {"goal_id"}:
            value = journal.source_lookup(params["goal_id"]) if journal.source_protocol else journal.lookup(params["goal_id"])
        elif op == "cancel" and set(params) == {"goal_id", "backend_instance", "control_epoch"}:
            outputs = journal.cancel(**params)
            value = journal.lookup(params["goal_id"])
        elif allow_control and op in {"renew", "retire", "revoke", "rearm", "evidence", "state"}:
            if op == "renew":
                context = {k:v for k,v in params.items() if k not in {"sequence", "valid_until_ns"}}
                execution_identity(context);journal._scope(context)
                uint(params['sequence']);uint(params['valid_until_ns'])
                if len(params)!=11:raise ValueError('invalid renewal')
            elif op == "retire":journal.retire(params)
            elif op == "revoke":
                if set(params)!={'control_epoch'}:raise ValueError('invalid revoke')
                uint(params['control_epoch'])
            elif op == "rearm":
                if set(params)!={'expected_epoch','new_epoch','reason'}:raise ValueError('invalid reset')
                uint(params['expected_epoch']);uint(params['new_epoch'])
                if not isinstance(params['reason'],str) or not params['reason'].strip() or len(params['reason'])>1024:raise ValueError('reset reason required')
            elif params:raise ValueError('parameters not supported')
            return [('execution_control', dict(id=rid,op=op,params=params))],dict(v='nav-exec/1',id=rid,_deferred=True)
        else: raise ValueError("unsupported execution operation/parameters")
        return outputs, dict(v="nav-exec/1", id=rid, ok=True, value=value)
    except (ValueError, TypeError, KeyError, RecursionError, OverflowError):
        # No raw data or credential is reflected into errors or logs.
        return [], dict(v="nav-exec/1", id=rid, ok=False, error="invalid, unauthorized or unavailable execution request")


def make_socket(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", port))
    s.setblocking(False)
    return s


def drain(sock, emit, on_bad=None, kind=OPERATOR, cache=None, now=time.monotonic, *, execution_mode=False, localization_resets=None,
          capabilities=None):
    """Read every pending datagram: emit(out, payload) for each message its request sends, then reply to its sender.
    If emit raises, the exception propagates before the reply (an undelivered command is never acknowledged)."""
    while True:
        try:
            raw, addr = sock.recvfrom(4096)
        except BlockingIOError:
            return
        outs, reply = handle(raw, kind, cache, now(), execution_mode=execution_mode, localization_resets=localization_resets,
                             capabilities=capabilities)
        for out, payload in outs:
            emit(out, payload)
        if reply["result"] == "bad_request" and on_bad:
            on_bad(raw)
        try:
            sock.sendto(json.dumps(reply).encode(), addr)
        except OSError:
            pass


def drain_execution(sock, emit, journal, *, token, now_ns=time.monotonic_ns, channel=None, max_requests=32):
    """Bound work per tick; an emit failure leaves an unknown delivery outcome."""
    if type(max_requests) is not int or not 1<=max_requests<=32:raise ValueError('request budget must be 1..32')
    if channel is not None:
        if getattr(channel,'protocol',None)=='nav-exec/2':
            outputs,expired=channel.tick(now_ns())
            for port,payload in outputs:emit(port,payload)
        else:expired=channel.expire(now_ns())
        for addr,reply in expired:
            try:sock.sendto(json.dumps(reply,allow_nan=False).encode(),addr)
            except OSError:pass
    for _ in range(max_requests):
        try: raw, addr = sock.recvfrom(65535)
        except BlockingIOError: return
        if channel is None:
            outputs,reply=handle_execution(raw,journal,token=token,now_ns=now_ns());replies=[(addr,reply)]
        else:outputs,replies=channel.receive(raw,addr,now_ns())
        for port,payload in outputs:emit(port,payload)
        for address,reply in replies:
            try:sock.sendto(json.dumps(reply,allow_nan=False).encode(),address)
            except OSError:pass


def _unique_pairs(pairs):
    value={}
    for k,v in pairs:
        if k in value:raise ValueError("duplicate JSON key")
        value[k]=v
    return value


def _decode(value, *, strict=False):
    try:
        b = bytes(value.to_numpy(zero_copy_only=False))
        return json.loads(b.decode("utf-8"),object_pairs_hook=_unique_pairs) if b and strict else (json.loads(b.decode("utf-8")) if b else None)
    except Exception:
        return None


def main():
    import numpy as np
    import pyarrow as pa
    from dora import Node
    localization_resets = None
    source_bindings = {}
    source_registry = None
    source_template = None
    # before any port is bound: a wrong advertised limit stops the node instead of being served
    capabilities_config = (load_capabilities_config(os.environ["NAV_CAPABILITIES_CONFIG"])
                           if os.environ.get("NAV_CAPABILITIES_CONFIG") else None)
    if os.environ.get("NAV_SOURCE_BINDING"):
        from pathlib import Path
        from source_binding import SourceRegistry, validate_local_template
        from execution_wire import strict_loads
        binding_config=strict_loads(Path(os.environ["NAV_SOURCE_BINDING"]).read_bytes())
        if set(binding_config)!={"manifest","node_id"} or binding_config["node_id"]!="navcmd":raise ValueError("navcmd source descriptor")
        source_template=strict_loads(Path(os.environ["NAV_SOURCE_CONFIG"]).read_bytes())
        manifest=binding_config["manifest"]
        validate_local_template(manifest,"navcmd",source_template)
        source_registry=SourceRegistry(manifest,str(__import__("uuid").uuid4()),Path("/proc/sys/kernel/random/boot_id").read_text().strip())

    if os.environ.get("NAV_SOURCE_CONFIG") and source_registry is None:
        from pathlib import Path
        from localization_reset import LocalizationResetSequencer
        config=json.loads(Path(os.environ["NAV_SOURCE_CONFIG"]).read_text())
        source_bindings=config["policy"]["bindings"]
        localization_resets=LocalizationResetSequencer(config["source_id"],str(__import__("uuid").uuid4()),config["policy"]["bindings"])
    # cache and capabilities exist before the /2 relay's describe closure that reads them
    execution_mode = bool(os.environ.get("NAV_EXECUTION_CONFIG"))
    port = int(os.environ.get("NAV_COMMAND_PORT", "9998"))
    app_port = "off" if execution_mode else os.environ.get("NAV_API_PORT", "9999")
    cache = StatusCache(os.environ.get("NAV_ROBOT_ID") or None)
    capabilities = build_capabilities(cache.robot_id, uuid.uuid4(), operator_port=port,
                                      app_port=int(app_port) if app_port.lower() != "off" else None,
                                      config=capabilities_config, execution_mode=execution_mode,
                                      operator_resets=bool(os.environ.get("NAV_SOURCE_CONFIG")))
    execution = None
    execution_sock = None
    execution_token = None
    execution_channel = None
    execution_v2 = False
    if execution_mode:
        from pathlib import Path
        from execution_journal import ExecutionJournal
        config = json.loads(Path(os.environ["NAV_EXECUTION_CONFIG"]).read_text())
        execution_v2 = config.get("protocol")=="nav-exec/2"
        if execution_v2 and source_registry is None:raise ValueError("/2 requires source startup registry")
        if source_registry is not None and not execution_v2:raise ValueError("source registry cannot use legacy /1 execution")
        execution_token = config["token"]
        if not isinstance(execution_token, str) or not execution_token or len(execution_token)>8192:
            raise ValueError("explicit execution credential required")
        execution = ExecutionJournal(robot_id=config["robot_id"],resource=config["resource"],
            boot_id=Path("/proc/sys/kernel/random/boot_id").read_text().strip(),backend_instance=source_registry.graph_id if execution_v2 else None,max_goals=config["max_goals"],source_protocol="nav-source/1" if localization_resets or execution_v2 else None,source_bindings=source_bindings)
        execution_sock = make_socket(int(config["port"]))
        if execution_v2:
            from execution_v2 import ExecutionRelayV2
            execution_channel=ExecutionRelayV2(source_registry,execution,config,
                                               api_capabilities=lambda: observed_capabilities(capabilities, cache))
        else:
            from execution_channel import ExecutionChannel
            execution_channel=ExecutionChannel(execution,token=execution_token,timeout_ns=config['relay_timeout_ns'],max_pending=config['max_pending'])
    sock = make_socket(port)
    app = make_socket(int(app_port)) if app_port.lower() != "off" else None
    node = Node()
    bad = [0]
    print(f"nav_command: operator port 127.0.0.1:{port}, navigation interface v{API_VERSION} "
          + (f"on 127.0.0.1:{app_port}" if app else "off"), flush=True)

    def emit(out, payload):
        if execution and localization_resets and out=="initialpose":execution.reset_ref=localization_resets.current
        node.send_output(out, pa.array(np.frombuffer(json.dumps(payload).encode(), np.uint8)))
        print(f"nav_command: {out} {json.dumps(payload)[:160]}", flush=True)

    def on_bad(raw):
        bad[0] += 1
        print(f"nav_command: dropped a bad command ({bad[0]} so far): {raw[:120]!r}", flush=True)

    if execution and not execution_v2:
        # Bind an identity without arming. The gate must acknowledge through its
        # trusted state input before any execution admission is possible.
        emit("execution_control", dict(id="initial-bind",op="bind",params=dict(robot_id=execution.robot_id,resource=execution.resource,
             backend_instance=execution.backend_instance,boot_id=execution.boot_id)))
        print(f"nav_command: private execution endpoint 127.0.0.1:{execution_sock.getsockname()[1]}",flush=True)

    def relay_result(result):
        outputs,replies=result
        for out,payload in outputs:emit(out,payload)
        for address,reply in replies:
            try:execution_sock.sendto(json.dumps(reply,allow_nan=False).encode(),address)
            except OSError:pass

    try:
        for ev in node:
            if ev["type"] != "INPUT":
                if execution_v2:
                    if ev["type"]=="INPUT_CLOSED":
                        relay_result(execution_channel.on_input_closed(ev.get("id"),time.monotonic_ns()))
                        if execution_channel.failed:break
                    elif ev["type"] in {"STOP","ERROR","NODE_FAILED"}:
                        relay_result(execution_channel.close(time.monotonic_ns()))
                        break
                continue
            if source_registry is not None:
                if ev["id"]=="tick":
                    actions=source_registry.tick(time.monotonic_ns())
                elif ev["id"] in {d["reply_port"] for d in source_registry.peers.values()}:
                    actions=source_registry.on_reply(ev["id"],_decode(ev["value"],strict=True),time.monotonic_ns())
                else: actions=[]
                for action in actions:emit(action["port"],action["payload"])
                if source_registry.failed:
                    if execution_v2:relay_result(execution_channel.close(time.monotonic_ns()))
                    break
                if not source_registry.ready:
                    if execution_v2 and ev["id"]=="tick":
                        drain_execution(execution_sock,emit,execution,token=execution_token,channel=execution_channel)
                    continue
                if localization_resets is None:
                    from localization_reset import LocalizationResetSequencer
                    roster=source_registry.description()["roster"]
                    source_bindings={s:roster[s] for s in source_template["policy"]["bindings"]}
                    source_bindings.update({s:source_registry.graph_id for s in source_registry.manifest["nodes"]["navcmd"]["source_ids"]})
                    localization_resets=LocalizationResetSequencer(source_template["source_id"],source_registry.graph_id,source_bindings)
                    if execution_v2:execution.source_bindings=dict(source_bindings)
            if ev["id"] == "tick":
                drain(sock, emit, on_bad, OPERATOR, cache, execution_mode=execution is not None, localization_resets=localization_resets,
                      capabilities=capabilities)
                if execution_sock is not None:
                    drain_execution(execution_sock,emit,execution,token=execution_token,channel=execution_channel)
                if app is not None:
                    drain(app, emit, on_bad, APP, cache, capabilities=capabilities)
            else:
                payload = _decode(ev["value"],strict=localization_resets is not None)
                if localization_resets and ev["id"]=="localization_reset_request":
                    try:
                        proposal=dict(payload);request=proposal.pop("request_ref");base=proposal.pop("base_reset_ref")
                        localization_resets.accept_proposal(request,base,proposal)
                        if (broadcast:=localization_resets.take_broadcast()) is not None:emit("initialpose",broadcast)
                    except (ValueError,KeyError,TypeError,OverflowError):pass
                cache.on_input(ev["id"], payload, time.monotonic())
                if execution_v2 and ev["id"]=="chassis":relay_result(execution_channel.on_chassis(payload,time.monotonic_ns()))
                if execution and ev["id"] in {"pose","trust","chassis"} and (not execution_v2 or ev["id"]!="chassis" or isinstance(payload,dict) and payload.get("kind")=="feedback"):
                    execution.observe_source({"pose":"pose","trust":"localization","chassis":"chassis"}[ev["id"]],payload,received_at_ns=time.monotonic_ns())
                if execution and isinstance(payload, dict):
                    if ev["id"]=="execution_reply":
                        if execution_v2:relay_result(execution_channel.on_gate_reply(payload,time.monotonic_ns()))
                        else:
                            for address,reply in execution_channel.finish(payload,time.monotonic_ns()):
                                try:execution_sock.sendto(json.dumps(reply,allow_nan=False).encode(),address)
                                except OSError:pass
                    if ev["id"] == "goal_status": execution.on_status(payload)
                    if ev["id"] == "gate" and isinstance(payload.get("execution"), dict):
                        try:
                            if execution_v2:relay_result(execution_channel.on_gate_state(payload["execution"],time.monotonic_ns()))
                            else:execution.observe_gate(payload["execution"])
                        except (ValueError, TypeError): execution.armed = False

    finally:
        if execution_v2:
            try:relay_result(execution_channel.close(time.monotonic_ns()))
            except Exception:pass  # Context may already be closed; driver deadlines remain authoritative.


if __name__ == "__main__":
    main()
