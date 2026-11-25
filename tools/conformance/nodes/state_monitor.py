#!/usr/bin/env python3
"""state_monitor -- conformance L1: logs the chassis node's state and nothing else (tools/conformance, R21).

The probe node (contract_probe.py) leaves the dataflow for C8 (upstream lost); this node stays, so the disarm the
chassis node must report after its upstream is gone can still be seen. It has no outputs and depends on nothing but
the chassis node's state. Run by dora with the daemon's python (the venv); the conformance tool never imports it.

env    MONITOR_LOG  JSON-lines log, each line with "t" = time.monotonic(): {"kind":"start"} once the node runs, then
                    {"kind":"state","msg"} per state, {"kind":"closed"} / {"kind":"stop"}
inputs state        the chassis node's state (JSON bytes in a uint8 array)"""
import json
import os
import time

from dora import Node

LOG = os.environ.get("MONITOR_LOG")


def decode(value):
    raw = bytes(value.to_numpy())
    try:
        return json.loads(raw) if raw else None
    except ValueError:
        return {"_raw": raw[:200].decode("utf-8", "replace")}


def main():
    log = open(LOG, "w", buffering=1) if LOG else None

    def rec(t, **kv):
        if log:
            kv["t"] = t
            log.write(json.dumps(kv) + "\n")

    node = Node()
    rec(time.monotonic(), kind="start")
    try:
        for ev in node:
            t = time.monotonic()
            typ = ev["type"]
            if typ == "STOP":
                rec(t, kind="stop")
                break
            if typ == "INPUT_CLOSED":
                rec(t, kind="closed", input=ev.get("id"))
                continue
            if typ == "INPUT" and ev["id"] == "state":
                rec(t, kind="state", msg=decode(ev["value"]))
    finally:
        if log:
            log.close()


if __name__ == "__main__":
    main()
