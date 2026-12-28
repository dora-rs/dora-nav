"""Finite source. The subscriber acknowledges only complete events."""

from pathlib import Path
import json, struct, time
import pyarrow as pa
from dora import Node

plan = json.loads(Path("plan.json").read_text())
node = Node()


def send(port, data):
    node.send_output(port, pa.array(memoryview(data), type=pa.uint8()))


i = 0
waiting = False
deadline = time.monotonic() + 30
for e in node:
    if e["type"] != "INPUT":
        continue
    if time.monotonic() > deadline:
        raise TimeoutError(f"event {i}")
    if waiting and Path(f"ack-{i}").exists():
        waiting = False
        i += 1
        deadline = time.monotonic() + 30
    if i == len(plan):
        break
    if not waiting:
        kind, t = plan[i]
        if kind == "reset":
            data = json.dumps(
                {
                    "header": {"timestamp": t, "frame_id": "map"},
                    "pose": {
                        "position": dict(x=0, y=0, z=0),
                        "orientation": dict(w=1, x=0, y=0, z=0),
                    },
                }
            ).encode()
            send("initialpose", data)
            if plan[0][0] == "wait":
                send("initialpose", data)  # duplicate must not advance generation
        else:
            data = Path(kind + ".bin").read_bytes()
            send("pointcloud", struct.pack("<dI", t, len(data) // 16) + data)
        with open("sent.jsonl", "a") as f:
            print(json.dumps(plan[i]), file=f)
        waiting = True
    send("pulse", b"1")
if i != len(plan):
    raise RuntimeError("source stopped early")
