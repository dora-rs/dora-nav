#!/usr/bin/env python3
"""sim_truth -- the simulator's pose as the localization, in L2 only (nav modules P2, spec 11.3).

A localization module whose description has no sim: (it cannot run on sim2d's data, e.g. lio3d: no 3D cloud in the
sim) is replaced by this one when the conformance kit assembles the simulation dataflow (profile_lib/assemble_sim.py).
It behaves as the idle sim_mission did before P2: the pose is sim2d's map_base forwarded as is (with the profile's
modules.sim2d.pose_error, if any), trust is 0 every 0.1 s, state is TRACKING at once and every 0.5 s. Its pose input
is on the sim.truth port, which only the simulator or a replay provides, so a profile's pipeline cannot choose it.

inputs : pose (sim.truth: pose.map_base/v1), tick (dora/timer/millis/50)
outputs: pose (pose.map_base/v1), trust (loc.trust/v1), state (loc.state/v1)"""
import json
import time

TRUST_PERIOD_S = 0.1
STATE_PERIOD_S = 0.5
EPS = 1e-6          # as sim_mission: a tick that is due within EPS sends


class TruthLoc:
    """The trust and state of a localization that is always right, on the node's clock t (s)."""

    def __init__(self):
        self.last_trust = self.last_state = None

    def on_tick(self, t):
        """[(output, message)] due at t: trust every TRUST_PERIOD_S, state every STATE_PERIOD_S, both on the first."""
        out = []
        if self.last_trust is None or t - self.last_trust >= TRUST_PERIOD_S - EPS:
            out.append(("trust", {"timestamp": t, "status": 0, "reason": "sim_truth"}))
            self.last_trust = t
        if self.last_state is None or t - self.last_state >= STATE_PERIOD_S - EPS:
            out.append(("state", {"timestamp": t, "state": "TRACKING", "reason": "sim_truth"}))
            self.last_state = t
        return out


def main():
    import numpy as np
    import pyarrow as pa
    from dora import Node

    node, loc, t0 = Node(), TruthLoc(), time.monotonic()
    for ev in node:
        if ev["type"] == "STOP":
            break
        if ev["type"] != "INPUT":
            continue
        if ev["id"] == "pose":
            node.send_output("pose", ev["value"])          # the same bytes
        elif ev["id"] == "tick":
            for out, msg in loc.on_tick(time.monotonic() - t0):
                node.send_output(out, pa.array(np.frombuffer(json.dumps(msg).encode(), np.uint8)))


if __name__ == "__main__":
    main()
