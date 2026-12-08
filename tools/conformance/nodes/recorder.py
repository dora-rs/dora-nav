#!/usr/bin/env python3
"""recorder -- writes every input event as a navrec v1 record (tools/conformance/navrec.py): the receive time
(time.monotonic()), the input's name and its raw bytes. Run by dora with the daemon's python.

env    NAVREC_OUT    the file to write
       NAVREC_TYPES  optional JSON {input: type or null}; written to the meta (the ports; replay reads the types)
       NAVREC_META   optional JSON object, more meta keys (make_dataset: the robot and the site; L1-loc checks them)
       NAVREC_UNRECORDED  optional comma list of inputs that are not written, only let the file be flushed (a timer:
                     a reader polling the file sees the last records even when nothing else arrives)
inputs any; the file is closed on Stop"""
import json
import os
import sys
import time

import pyarrow as pa
from dora import Node

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from navrec import Writer  # noqa: E402


def main():
    out = os.environ["NAVREC_OUT"]
    ports = json.loads(os.environ.get("NAVREC_TYPES") or "{}")
    meta = dict(json.loads(os.environ.get("NAVREC_META") or "{}"), ports=ports)
    w = Writer(out, meta)
    unrecorded = set(filter(None, (os.environ.get("NAVREC_UNRECORDED") or "").split(",")))
    pa.array([], type=pa.uint8()).to_numpy(zero_copy_only=False)      # warm up: the first to_numpy() is slow
    node = Node()
    try:
        for ev in node:
            t = time.monotonic()
            if ev["type"] == "STOP":
                break
            if ev["type"] == "INPUT":
                if ev["id"] in unrecorded:
                    w.flush_if_due()
                else:
                    w.add(t, ev["id"], bytes(ev["value"].to_numpy()))
    finally:
        w.close()


if __name__ == "__main__":
    main()
