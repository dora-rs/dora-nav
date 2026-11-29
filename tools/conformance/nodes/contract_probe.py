#!/usr/bin/env python3
"""contract_probe -- the conformance L1 test driver node (tools/conformance, docs/CHASSIS_CONTRACT.md).

Stands in for cmd_gate / navcmd in front of the chassis node under test and records what the chassis node says.
Run by dora with the daemon's python (the venv); the conformance tool itself never imports this file.

env    PROBE_CTL_PORT  UDP control port on 127.0.0.1 (default 19995); SO_REUSEADDR off, so a leftover probe makes
                       this one fail instead of sharing the port
       PROBE_LOG       JSON-lines log, one object per line, each with "t" = time.monotonic()
inputs state, odom     from the chassis node (logged as {"t","kind":"state"|"odom","msg"})
       tick            dora/timer/millis/20: the control socket is drained and the command stream sent here
outputs cmd_vel, arm, estop   (JSON bytes in a uint8 array, as sim_mission.py; every send logged as
                       {"t","kind":"sent","out","msg"} with t taken right after the send)

Control requests (JSON datagrams, each may carry an "id" that the reply echoes), applied in the tick handler; the
reply {"ok":true,...} goes out after the op took effect:
  {"op":"stream","v":x,"w":y}  from now on one cmd_vel per tick (the first is sent at once); reply "t" = its send time
  {"op":"stream_off"}          stop the stream; reply "t_last" = send time of the last cmd_vel
  {"op":"arm","value":b} / {"op":"estop","value":b}   one message each; reply "t" = its send time
  {"op":"estop_raw","payload":p}  one malformed estop message (contract: taken as an e-stop), p one of
                               MALFORMED_ESTOP: empty (no bytes), not_json, no_key ({"stop":true}), not_bool
                               ({"estop":"yes"}); logged as sent with "raw"; reply "t" = its send time
  {"op":"ping"}                reply "t", "t_ready" (the first tick)
  {"op":"exit"}                log {"kind":"exit"}, reply "t" = that time, leave: the chassis node sees InputClosed
Dora's Stop: log {"kind":"stop"} and leave (nothing is sent after it). A closed input is logged, never a reason to
leave: the chassis node crashing must not take the probe with it."""
import json
import os
import socket
import time

import numpy as np
import pyarrow as pa
from dora import Node

PORT = int(os.environ.get("PROBE_CTL_PORT", "19995"))
LOG = os.environ.get("PROBE_LOG")


def encode(msg):
    return pa.array(np.frombuffer(json.dumps(msg).encode(), np.uint8))


def decode(value):
    raw = bytes(value.to_numpy())
    try:
        return json.loads(raw) if raw else None
    except ValueError:
        return {"_raw": raw[:200].decode("utf-8", "replace")}


# the malformed estop messages of C6.estop_malformed_<name> (docs/CHASSIS_CONTRACT.md input estop): raw bytes
MALFORMED_ESTOP = {"empty": b"", "not_json": b"estop!", "no_key": b'{"stop": true}', "not_bool": b'{"estop": "yes"}'}


def twist(v, w):
    return {"linear": {"x": v, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": w}}


class Probe:
    def __init__(self, node, sock, log):
        self.node, self.sock, self.log = node, sock, log
        self.stream = None          # (v, w) while streaming
        self.t_ready = None
        self.t_last_cmd = None
        self.sent_this_tick = False

    def rec(self, t, **kv):
        if self.log:
            kv["t"] = t
            self.log.write(json.dumps(kv) + "\n")

    def send(self, out, msg):
        self.node.send_output(out, encode(msg))
        t = time.monotonic()
        self.rec(t, kind="sent", out=out, msg=msg)
        if out == "cmd_vel":
            self.t_last_cmd = t
            self.sent_this_tick = True
        return t

    def send_raw(self, out, raw):
        self.node.send_output(out, pa.array(np.frombuffer(raw, np.uint8)))
        t = time.monotonic()
        self.rec(t, kind="sent", out=out, raw=raw.decode("utf-8", "replace"))
        return t

    def reply(self, addr, rid, **kv):
        kv.setdefault("ok", True)
        if rid is not None:
            kv["id"] = rid
        try:
            self.sock.sendto(json.dumps(kv).encode(), addr)
        except OSError:
            pass

    def requests(self):
        while True:
            try:
                data, addr = self.sock.recvfrom(65536)
            except (BlockingIOError, InterruptedError):
                return
            except OSError:
                return
            try:
                op = json.loads(data)
                if not isinstance(op, dict):
                    raise ValueError("not an object")
            except ValueError as e:
                self.reply(addr, None, ok=False, error="bad request: %s" % e)
                continue
            yield op, addr

    def apply(self, op, addr):
        """Apply one request and answer it. True when the probe must leave."""
        name, rid = op.get("op"), op.get("id")
        self.rec(time.monotonic(), kind="op", op=op)
        if name == "stream":
            try:
                v, w = float(op["v"]), float(op["w"])
            except (KeyError, TypeError, ValueError):
                self.reply(addr, rid, ok=False, error="stream needs numbers v and w")
                return False
            self.stream = (v, w)
            self.reply(addr, rid, t=self.send("cmd_vel", twist(v, w)))
        elif name == "stream_off":
            self.stream = None
            self.reply(addr, rid, t=time.monotonic(), t_last=self.t_last_cmd)
        elif name in ("arm", "estop"):
            value = op.get("value")
            if not isinstance(value, bool):
                self.reply(addr, rid, ok=False, error="%s needs a boolean value" % name)
                return False
            self.reply(addr, rid, t=self.send(name, {name: value}))
        elif name == "estop_raw":
            raw = MALFORMED_ESTOP.get(op.get("payload"))
            if raw is None:
                self.reply(addr, rid, ok=False, error="estop_raw needs payload in %s" % sorted(MALFORMED_ESTOP))
                return False
            self.reply(addr, rid, t=self.send_raw("estop", raw))
        elif name == "ping":
            self.reply(addr, rid, t=time.monotonic(), t_ready=self.t_ready)
        elif name == "exit":
            t = time.monotonic()
            self.rec(t, kind="exit")
            if self.log:
                self.log.flush()
            self.reply(addr, rid, t=t)
            return True
        else:
            self.reply(addr, rid, ok=False, error="unknown op %r" % name)
        return False

    def on_tick(self, t):
        """True when the probe must leave."""
        if self.t_ready is None:
            self.t_ready = t
            self.rec(t, kind="ready")
        self.sent_this_tick = False
        for op, addr in self.requests():
            if self.apply(op, addr):
                return True
        if self.stream is not None and not self.sent_this_tick:
            self.send("cmd_vel", twist(*self.stream))
        return False


def main():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 0)
    sock.bind(("127.0.0.1", PORT))        # fails here, before the node starts, if the port is taken
    sock.setblocking(False)
    log = open(LOG, "w", buffering=1) if LOG else None
    node = Node()
    probe = Probe(node, sock, log)
    try:
        for ev in node:
            typ = ev["type"]
            t = time.monotonic()
            if typ == "STOP":
                probe.rec(t, kind="stop")
                break
            if typ == "INPUT_CLOSED":
                probe.rec(t, kind="closed", input=ev.get("id"))
                continue
            if typ != "INPUT":
                continue
            iid = ev["id"]
            if iid == "tick":
                if probe.on_tick(t):
                    break
            elif iid in ("state", "odom"):
                probe.rec(t, kind=iid, msg=decode(ev["value"]))
    finally:
        sock.close()
        if log:
            log.close()
    # leaving main() drops the node: dora closes its outputs and the chassis node gets InputClosed


if __name__ == "__main__":
    main()
