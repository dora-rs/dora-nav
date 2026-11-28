"""nav_logger -- black box for the live navigation dataflow (Plan 7 M5): every input (small JSON messages only) is appended
as one line {"recv": wall_time, "msg": {...}} to $NAV_LOG_DIR/<start time>/<input id>.jsonl, flushed per line.
NAV_LOG_DIR default: ~/nvme/tracer_nav/dora_logs; tools/profile sets NAV_LOG_DIR = ~/nvme/<robot_id>_nav/dora_logs
for every robot whose robot_id is not tracer. About 10 MB per hour of driving; delete old runs by hand."""
import json
import os
import time

from dora import Node

root = os.path.expanduser(os.environ.get("NAV_LOG_DIR", "~/nvme/tracer_nav/dora_logs"))
d = os.path.join(root, time.strftime("%Y%m%d_%H%M%S"))
os.makedirs(d, exist_ok=True)
files, n = {}, {}
print(f"nav_logger: {d}", flush=True)
for ev in Node():
    if ev["type"] != "INPUT":
        continue
    i = ev["id"]
    f = files.get(i) or files.setdefault(i, open(os.path.join(d, f"{i}.jsonl"), "w", buffering=1))
    try:
        m = json.loads(bytes(ev["value"].to_numpy()).decode())
    except Exception:
        m = {"raw_bytes": len(ev["value"])}
    f.write(json.dumps({"recv": time.time(), "msg": m}) + "\n")
    n[i] = n.get(i, 0) + 1
for f in files.values():
    f.close()
print("nav_logger:", n, flush=True)
