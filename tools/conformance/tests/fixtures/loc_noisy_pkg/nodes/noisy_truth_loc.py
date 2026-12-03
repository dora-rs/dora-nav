#!/usr/bin/env python3
"""noisy_truth_loc -- the test package's localization: the truth plus Gaussian noise, published per scan.

inputs : scan (scan.sensor/v1; only its arrival matters), truth (pose.map_base/v1 on sim.truth; optional),
         initialpose (initialpose/v1), tick (dora/timer/millis/100)
outputs: pose (pose.map_base/v1), trust (loc.trust/v1), state (loc.state/v1)
The contract (docs/LOCALIZATION_CONTRACT.md): one pose / trust / state per scan that came in since the last tick,
state at once when it changes, trust 0 only while TRACKING with a fresh scan; no scan for scan_timeout_s: nothing."""
import json
import math
import random
import time

RELOC_S = 0.5           # RELOCALIZING for this long after the first scan / an initialpose, then CONVERGING


class NoisyTruthLoc:
    def __init__(self, sigma_xy=0.02, sigma_yaw_deg=0.5, converge_s=1.0, scan_timeout_s=0.5, seed=1):
        self.sigma_xy, self.sigma_yaw = sigma_xy, math.radians(sigma_yaw_deg)
        self.converge_s, self.scan_timeout_s = converge_s, scan_timeout_s
        self.rng = random.Random(seed)
        self.truth = None
        self.since = None           # start of this (re)localization: the first scan, or the first scan after initialpose
        self.reset = False
        self.last_scan = self.done_scan = None
        self.state = "WAIT_DATA"

    def on_truth(self, t, msg):
        self.truth = msg

    def on_scan(self, t):
        self.last_scan = t
        if self.since is None or self.reset:
            self.since, self.reset = t, False

    def on_initialpose(self, t):
        self.reset = True

    def _state(self, t):
        if self.since is None:
            return "WAIT_DATA"
        if self.reset:
            return "RELOCALIZING"
        age = t - self.since
        return "RELOCALIZING" if age < RELOC_S else "CONVERGING" if age < self.converge_s else "TRACKING"

    def on_tick(self, t):
        """[(output, message)]: nothing without a scan for scan_timeout_s; else for a scan that came since the last
        tick the pose (with truth), the trust and the state; a state change at once."""
        if self.last_scan is None or t - self.last_scan > self.scan_timeout_s + 1e-9:
            return []
        if self.reset:                          # an initialpose: RELOCALIZING from the next scan on
            self.since, self.reset = self.last_scan, False
        state = self._state(t)
        out = []
        new_scan = self.last_scan != self.done_scan
        if new_scan or state != self.state:
            if new_scan and self.truth is not None:
                out.append(("pose", self._noisy(self.truth)))
            ok = state == "TRACKING"
            out.append(("trust", {"timestamp": t, "status": 0 if ok else 2, "reason": "ok" if ok else state.lower()}))
            out.append(("state", {"timestamp": t, "state": state, "reason": "noisy_truth"}))
            self.done_scan, self.state = self.last_scan, state
        return out

    def _noisy(self, msg):
        m = json.loads(json.dumps(msg))
        p, q = m["pose"]["position"], m["pose"]["orientation"]
        p["x"] += self.rng.gauss(0.0, self.sigma_xy)
        p["y"] += self.rng.gauss(0.0, self.sigma_xy)
        yaw = 2 * math.atan2(q["z"], q["w"]) + self.rng.gauss(0.0, self.sigma_yaw)
        q.update(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
        return m


def main():
    import numpy as np
    import pyarrow as pa
    from dora import Node

    node, loc, t0 = Node(), NoisyTruthLoc(), time.monotonic()
    for ev in node:
        if ev["type"] == "STOP":
            break
        if ev["type"] != "INPUT":
            continue
        t = time.monotonic() - t0
        if ev["id"] == "scan":
            loc.on_scan(t)
        elif ev["id"] == "truth":
            loc.on_truth(t, json.loads(bytes(ev["value"].to_numpy()).decode()))
        elif ev["id"] == "initialpose":
            loc.on_initialpose(t)
        elif ev["id"] == "tick":
            for out, msg in loc.on_tick(t):
                node.send_output(out, pa.array(np.frombuffer(json.dumps(msg).encode(), np.uint8)))


if __name__ == "__main__":
    main()
