#!/usr/bin/env python3
"""replay -- sends a navrec v1 recording back at its original relative timing, mono stamps shifted to look live.
Run by dora with the daemon's python.

env    NAVREC_IN     the recording
       NAVREC_DELAY_S  optional: seconds to wait before the first record (the module under test is still starting)
       NAVREC_TYPES  JSON {output: type} (overrides the types in the file's meta; a type is looked up in the registry)
inputs tick          dora/timer/millis/5; each tick sends the records that are due
outputs <the recorded names>, and "done" (once, after the last record; then the node ends)"""
import json
import os
import sys
import time

import pyarrow as pa
from dora import Node

CONF = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, CONF)
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(CONF)), "tools", "profile"))
from navrec import port_entries, read_records, replay_schedule, shift_stamp  # noqa: E402


def main():
    meta, recs = read_records(os.environ["NAVREC_IN"])
    ports = dict(meta.get("ports") or {})
    ports.update(json.loads(os.environ.get("NAVREC_TYPES") or "{}"))
    entries = {}
    if any(ports.values()):
        from profile_lib.types import load_types
        reg = load_types([os.path.dirname(os.path.dirname(CONF))])
        try:
            entries = port_entries(ports, reg)
        except ValueError as e:
            sys.exit("replay: %s" % e)
    node = Node()
    delay = float(os.environ.get("NAVREC_DELAY_S") or 0)
    t_start = time.monotonic()
    sched, i, offset = None, 0, 0.0
    for ev in node:
        if ev["type"] == "STOP":
            break
        if ev["type"] != "INPUT" or ev["id"] != "tick":
            continue
        now = time.monotonic()
        if now - t_start < delay:
            continue
        if sched is None:
            sched = replay_schedule(recs, now)
            offset = now - recs[0].t if recs else 0.0
        while i < len(sched) and sched[i][0] <= now:
            r = sched[i][1]
            data = shift_stamp(r.data, entries.get(r.name), offset)
            node.send_output(r.name, pa.array(list(data), type=pa.uint8()))
            i += 1
        if i >= len(sched):
            node.send_output("done", pa.array([1], type=pa.uint8()))
            break          # the dataflow's other nodes see this node's outputs close


if __name__ == "__main__":
    main()
