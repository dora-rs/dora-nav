#!/usr/bin/env python3
"""Test source: 20 numbered byte messages, one per 50 ms (the first on the first tick), then it ends.
Output "data": 8 bytes = <Q index> + 24 bytes of a pattern, so a replay can be compared byte for byte."""
import struct
import time

import pyarrow as pa
from dora import Node

node = Node()
n = 0
T0 = time.monotonic()
for ev in node:
    if ev["type"] == "STOP":
        break
    if ev["type"] == "INPUT" and ev["id"] == "tick":
        if time.monotonic() - T0 < 1.5:      # the recorder is still starting: ticks queued meanwhile are dropped
            continue
        raw = struct.pack("<Q", n) + bytes((n * 7 + i) & 0xFF for i in range(24))
        node.send_output("data", pa.array(list(raw), type=pa.uint8()))
        n += 1
        if n == 20:
            break
