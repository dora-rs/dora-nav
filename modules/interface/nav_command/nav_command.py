"""nav_command -- the entry for human commands into a navigation dataflow (Plan 7 M5; design §4.5: arm comes only from
a person: this node, driven by tools/tracer_ctl.py, or the inspection bridge later).

Listens for UDP datagrams on 127.0.0.1:${NAV_COMMAND_PORT:-9998} (loopback only: nothing off the robot can arm it).
Each datagram is one JSON command; on every `tick` input the pending ones become outputs, and the sender gets a reply
datagram {"ok": true, "outputs": [...]} (or {"ok": false, "outputs": []} for a bad command) once they are sent. No reply
= not delivered (tools/tracer_ctl.py says so).
  {"cmd":"arm"} / {"cmd":"disarm"}             -> arm      {"arm": true / false}
  {"cmd":"estop"} / {"cmd":"release"}          -> estop    {"estop": true / false}
  {"cmd":"goal","x","y","yaw"?,"id"?}          -> goal     {"id","source":"user","x","y","yaw"?}   (yaw in rad)
  {"cmd":"initialpose","x","y","yaw"}          -> initialpose {"header":{"timestamp","frame_id":"map"},"pose":{...},
                                                              "source":"manual"}  (loc_refine / hdl / loc_trust format)
Anything else is counted and dropped.
"""
import json
import math
import os
import socket
import time


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def parse_command(raw):
    """One datagram -> [(output_id, payload)], [] when it is not a valid command. Never raises: one hostile datagram
    (a 400-digit number, deep nesting ...) must not take the command channel -- disarm and estop -- down."""
    try:
        return _parse(raw)
    except Exception:
        return []


def _parse(raw):
    c = json.loads(raw)
    if not isinstance(c, dict):
        return []
    k = c.get("cmd")
    if k in ("arm", "disarm"):
        return [("arm", {"arm": k == "arm"})]
    if k in ("estop", "release"):
        return [("estop", {"estop": k == "estop"})]
    if k == "goal":
        if not (_num(c.get("x")) and _num(c.get("y"))) or ("yaw" in c and not _num(c["yaw"])):
            return []
        g = {"id": str(c.get("id") or f"g{int(time.time() * 1000) % 100000000}"), "source": "user",
             "x": float(c["x"]), "y": float(c["y"])}
        if "yaw" in c:
            g["yaw"] = float(c["yaw"])
        return [("goal", g)]
    if k == "initialpose":
        if not (_num(c.get("x")) and _num(c.get("y")) and _num(c.get("yaw"))):
            return []
        y = float(c["yaw"])
        return [("initialpose", {"header": {"timestamp": time.time(), "frame_id": "map"},
                                 "pose": {"position": {"x": float(c["x"]), "y": float(c["y"]), "z": 0.0},
                                          "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(y / 2), "w": math.cos(y / 2)}},
                                 "source": "manual"})]
    return []


def make_socket(port):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", port))
    s.setblocking(False)
    return s


def drain(sock, emit, on_bad=None):
    """Read every pending datagram: emit(out, payload) for each command it holds, then reply to its sender. If emit
    raises, the exception propagates before the reply (an undelivered command is never acknowledged)."""
    while True:
        try:
            raw, addr = sock.recvfrom(4096)
        except BlockingIOError:
            return
        outs = parse_command(raw)
        for out, payload in outs:
            emit(out, payload)
        if not outs and on_bad:
            on_bad(raw)
        try:
            sock.sendto(json.dumps({"ok": bool(outs), "outputs": [o for o, _ in outs]}).encode(), addr)
        except OSError:
            pass


def main():
    import numpy as np
    import pyarrow as pa
    from dora import Node
    port = int(os.environ.get("NAV_COMMAND_PORT", "9998"))
    sock = make_socket(port)
    node = Node()
    bad = [0]
    print(f"nav_command: listening on 127.0.0.1:{port}", flush=True)

    def emit(out, payload):
        node.send_output(out, pa.array(np.frombuffer(json.dumps(payload).encode(), np.uint8)))
        print(f"nav_command: {out} {json.dumps(payload)[:160]}", flush=True)

    def on_bad(raw):
        bad[0] += 1
        print(f"nav_command: dropped a bad command ({bad[0]} so far): {raw[:120]!r}", flush=True)

    for ev in node:
        if ev["type"] == "INPUT" and ev["id"] == "tick":
            drain(sock, emit, on_bad)


if __name__ == "__main__":
    main()
