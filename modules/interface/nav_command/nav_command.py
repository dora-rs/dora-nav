"""nav_command -- the entry for human commands into a navigation dataflow (Plan 7 M5; design §4.5: arm comes only from
a person: this node, driven by tools/tracer_ctl.py, or the inspection bridge later).

Listens for UDP datagrams on 127.0.0.1:${NAV_COMMAND_PORT:-9998} (loopback only: nothing off the robot can arm it).
Each datagram is one JSON command; on every `tick` input the pending ones become outputs:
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
    """One datagram -> [(output_id, payload)], [] when it is not a valid command."""
    try:
        c = json.loads(raw)
    except (ValueError, UnicodeDecodeError):
        return []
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


def main():
    import numpy as np
    import pyarrow as pa
    from dora import Node
    port = int(os.environ.get("NAV_COMMAND_PORT", "9998"))
    sock = make_socket(port)
    node = Node()
    bad = 0
    print(f"nav_command: listening on 127.0.0.1:{port}", flush=True)
    for ev in node:
        if ev["type"] != "INPUT" or ev["id"] != "tick":
            continue
        while True:
            try:
                raw = sock.recv(4096)
            except BlockingIOError:
                break
            outs = parse_command(raw)
            if not outs:
                bad += 1
                print(f"nav_command: dropped a bad command ({bad} so far): {raw[:120]!r}", flush=True)
            for out, payload in outs:
                node.send_output(out, pa.array(np.frombuffer(json.dumps(payload).encode(), np.uint8)))
                print(f"nav_command: {out} {json.dumps(payload)[:160]}", flush=True)


if __name__ == "__main__":
    main()
