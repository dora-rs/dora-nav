"""Finite Sim2D mission. Pair simulated poses with HDL-compatible health events."""

import json
from pathlib import Path

import pyarrow as pa
from dora import Node


def run():
    node = Node()

    def send(port, msg):
        node.send_output(port, pa.array(memoryview(json.dumps(msg).encode()), type=pa.uint8()))

    started = failed = stopped = resumed = False
    lost = replanned = False
    last = None
    loss_seq = None
    for event in node:
        if event["type"] != "INPUT":
            continue
        port = event["id"]
        msg = json.loads(event["value"].to_numpy().tobytes())
        if port == "truth":
            last = msg
            if last["collisions"]:
                raise RuntimeError("Sim2D collision")
        if port == "plan" and msg["reason"] == "loc_lost":
            failed = True
        if port == "plan" and failed and msg["success"]:
            replanned = msg["localization"]["header_seq"] >= loss_seq + 10
        if port == "cmd":
            v, w = msg["linear"]["x"], msg["angular"]["z"]
            started |= v > 0
            if lost and stopped and (v != 0 or w != 0):
                raise RuntimeError("motion resumed during localization loss")
            stopped |= lost and failed and v == w == 0
            resumed |= stopped and not lost and v > 0
        if port == "pose":
            header = msg["header"]
            seq = header["seq"]
            if started and loss_seq is None and msg["pose"]["position"]["x"] > 1.25:
                loss_seq = seq
            lost = loss_seq is not None and seq < loss_seq + 10
            header.update(header_seq=seq, stamp_ns=round(header["timestamp"] * 1e9),
                          clock_domain="sim", validity="invalid" if lost else "ok")
            send("loc_status", dict(schema="hdl.localization_status/v1", state="lost" if lost else "converged",
                                    generation=1, header=dict(header, frame_id="none")))
            if not lost:
                header["generation"] = 1
                send("pose", msg)
            if seq == 5:
                send("goal", dict(id="trip", x=3, y=1))
        if port == "result" and msg["state"] != "ACTIVE":
            if (msg["state"] != "SUCCEEDED" or not resumed or not replanned or last is None
                    or abs(last["x"] - 3) > .08 or abs(last["y"] - 1) > .08):
                raise RuntimeError(f"unexpected result {msg}, resumed={resumed}, last={last}")
            Path("result.json").write_text(json.dumps(dict(truth=last, stopped=stopped, replanned=replanned, resumed=resumed)))
            return


if __name__ == "__main__":
    run()
