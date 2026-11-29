"""nav_api_zenoh -- the remote transport of the navigation interface v1 (docs/NAV_API.md): a Zenoh queryable that
authenticates each request and forwards it to nav_command's application port (loopback UDP). The rules of the
interface (arm / release refused, a goal only while armed ...) stay in nav_command; this node adds only what a network
needs: a token, a rate limit and refusing arm / release before they reach the robot.

Key expression: navapi/<NAV_ROBOT_ID>/v1/cmd. A query's payload is one v1 request (JSON object, at most 1024 bytes) plus
"token"; the reply is nav_command's v1 reply, or the gateway's own refusal (same shape, "v": 1):
  bad_token     goal / cancel / initialpose / status without the robot's token
  disabled      no usable token (the file is missing, unreadable, empty or readable by group / others): those commands
                are closed; estop and disarm stay open
  rate_limited  goal + initialpose beyond NAV_ZENOH_MAX_GOAL_PER_S (a token bucket, burst 2)
  not_allowed   arm and release: never from the network
  bad_request   not a JSON object with a known cmd, or too long
  unavailable   nav_command did not answer
estop and disarm need no token and no rate limit: anyone on the network may stop the robot (as the Studio bridge).
The token never appears in a reply or a log line; the comparison takes constant time.

Env: NAV_ROBOT_ID, NAV_API_PORT (nav_command's application port, 9999), NAV_ZENOH_LISTEN (comma-separated Zenoh
endpoints, default tcp/127.0.0.1:7460), NAV_ZENOH_TOKEN_FILE (default ~/.config/dora-nav/nav_api_token),
NAV_ZENOH_MAX_GOAL_PER_S (2). Needs the eclipse-zenoh package (1.10.2, as Studio's bridge) in the daemon's python.
Make a token: ( umask 077; mkdir -p ~/.config/dora-nav; head -c 24 /dev/urandom | base64 > ~/.config/dora-nav/nav_api_token )
"""
import hmac
import json
import os
import stat
import sys
import time

MAX_REQUEST = 1024
OPEN = ("estop", "disarm")                         # no token, no rate limit
NEED_TOKEN = ("goal", "cancel", "initialpose", "status")
RATE_LIMITED = ("goal", "initialpose")
NEVER = ("arm", "release")
KEY = "navapi/%s/v1/cmd"


def read_token(path):
    """(token, why): the token, or None and why it is not usable."""
    path = os.path.expanduser(path)
    try:
        st = os.stat(path)
    except OSError as e:
        return None, "token file %s: %s" % (path, e.strerror)
    if st.st_mode & (stat.S_IRWXG | stat.S_IRWXO):
        return None, "token file %s: readable by group or others (chmod 600 it)" % path
    try:
        with open(path) as f:
            tok = f.read().strip()
    except OSError as e:
        return None, "token file %s: %s" % (path, e.strerror)
    if not tok:
        return None, "token file %s: empty" % path
    return tok, ""


class TokenBucket:
    def __init__(self, per_s, burst=2.0):
        self.rate, self.burst, self.level, self.t = float(per_s), float(burst), float(burst), None

    def take(self, t):
        if self.t is not None:
            self.level = min(self.burst, self.level + (t - self.t) * self.rate)
        self.t = t
        if self.level >= 1.0:
            self.level -= 1.0
            return True
        return False


def _refusal(req, result, reason):
    rid = req.get("id") if isinstance(req, dict) else None
    cmd = req.get("cmd") if isinstance(req, dict) else None
    return {"v": 1, "id": rid if isinstance(rid, str) else None, "cmd": cmd if isinstance(cmd, str) else None,
            "result": result, "reason": reason, "ok": False}


class Gateway:
    """The gateway's logic: forward(cmd, fields) -> nav_command's reply (raises on no reply); now() -> seconds."""

    def __init__(self, token, forward, now=time.monotonic, max_goal_per_s=2.0, token_why=""):
        self.token, self.token_why, self.forward, self.now = token, token_why, forward, now
        self.bucket = TokenBucket(max_goal_per_s)

    def handle(self, payload):
        if not isinstance(payload, (bytes, bytearray)) or len(payload) > MAX_REQUEST:
            return _refusal(None, "bad_request", "empty or longer than %d bytes" % MAX_REQUEST)
        try:
            req = json.loads(payload)
        except ValueError:
            return _refusal(None, "bad_request", "not JSON")
        if not isinstance(req, dict) or not isinstance(req.get("cmd"), str):
            return _refusal(req, "bad_request", "not a request object with a cmd")
        cmd = req["cmd"]
        if cmd in NEVER:
            return _refusal(req, "not_allowed", "%s is for the people at the robot" % cmd)
        if cmd not in OPEN and cmd not in NEED_TOKEN:
            return _refusal(req, "bad_request", "unknown cmd %r" % cmd[:32])
        if cmd in NEED_TOKEN:
            if self.token is None:
                return _refusal(req, "disabled", "no usable token on the robot (%s)" % self.token_why)
            given = req.get("token")
            if not isinstance(given, str) or not hmac.compare_digest(given.encode(), self.token.encode()):
                return _refusal(req, "bad_token", "token missing or wrong")
        if cmd in RATE_LIMITED and not self.bucket.take(self.now()):
            return _refusal(req, "rate_limited", "goal / initialpose rate limit")
        fields = {k: v for k, v in req.items() if k not in ("cmd", "token")}
        try:
            return self.forward(cmd, fields)
        except Exception as e:   # noqa: BLE001  (no reply from nav_command)
            return _refusal(req, "unavailable", "nav_command: %s" % str(e)[:120])


def _nav_client():
    import importlib.util
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.join(here, "..", "..", "..", "tools", "nav_api", "nav_client.py")
    spec = importlib.util.spec_from_file_location("nav_client", path)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def main():
    import zenoh
    from dora import Node
    robot_id = os.environ.get("NAV_ROBOT_ID") or "robot"
    listen = [e.strip() for e in os.environ.get("NAV_ZENOH_LISTEN", "tcp/127.0.0.1:7460").split(",") if e.strip()]
    token, why = read_token(os.environ.get("NAV_ZENOH_TOKEN_FILE", "~/.config/dora-nav/nav_api_token"))
    nav = _nav_client().NavClient(int(os.environ.get("NAV_API_PORT", "9999")), timeout=1.0)
    gw = Gateway(token, lambda cmd, fields: nav.request(cmd, **fields),
                 max_goal_per_s=float(os.environ.get("NAV_ZENOH_MAX_GOAL_PER_S", "2")), token_why=why)
    cfg = zenoh.Config()
    cfg.insert_json5("mode", json.dumps("peer"))
    cfg.insert_json5("listen/endpoints", json.dumps(listen))
    cfg.insert_json5("scouting/multicast/enabled", "false")
    session = zenoh.open(cfg)
    key = KEY % robot_id

    def on_query(q):
        payload = q.payload.to_bytes() if q.payload is not None else b""
        reply = gw.handle(payload)
        q.reply(q.key_expr, json.dumps(reply))
        print("nav_api_zenoh: %s %s -> %s" % (str(reply.get("cmd"))[:32], reply.get("id"), reply.get("result")),
              flush=True)
    qa = session.declare_queryable(key, on_query)
    print("nav_api_zenoh: %s on %s, forwarding to nav_command 127.0.0.1:%s; goal/cancel/initialpose/status %s"
          % (key, ", ".join(listen), os.environ.get("NAV_API_PORT", "9999"),
             "need the token" if token else "CLOSED (%s); estop/disarm open" % why), flush=True)
    try:
        for ev in Node():
            if ev["type"] == "STOP":
                break
    finally:
        qa.undeclare()
        session.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
