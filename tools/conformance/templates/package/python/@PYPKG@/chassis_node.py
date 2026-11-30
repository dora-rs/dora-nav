"""The @DRIVER@ chassis adapter as a dora node (Dora Nav docs/CHASSIS_CONTRACT.md), scaffolded by Dora Nav
tools/conformance/new_kit.py --package. Complete as scaffolded: the contract logic is core.py, the protocol link.py;
this module only moves events between dora, the core and the link.

argv[1]  JSON config (gen/chassis.json, rendered by Dora Nav's tools/profile from config/@DRIVER@_default.json, the
         profile's chassis.params and kinematics)
inputs   cmd_vel {"linear":{"x"},"angular":{"z"}}, arm {"arm":bool}, estop {"estop":bool} (a malformed estop is an
         e-stop), tick (dora/timer/millis/20): the link is polled, the core ticked, its Outs sent, state published
outputs  state (on every change and at least every 0.2 s)
INPUT_CLOSED / NODE_FAILED: an upstream node is gone -> stop if armed. STOP, SIGTERM, SIGINT, end of stream: if armed,
the stop sequence (zeros for stop_hold_s, then standby) ticked here.

dora is imported in main() only: the logic is tested without it (tests/)."""
import json
import signal
import sys
import time

from .core import Core, load_params, parse_arm, parse_cmd_vel, parse_estop
from .link import Link

TICK_S = 0.02
STOP_SLACK_S = 0.3


def _bytes(value):
    """The bytes of a dora input value (an Arrow uint8 array); b"" when it cannot be read as one."""
    try:
        arr = value.to_numpy(zero_copy_only=False)
        return arr.tobytes() if str(arr.dtype) == "uint8" else b""
    except Exception:
        return b""


def main(argv=None):
    argv = sys.argv if argv is None else argv
    if len(argv) < 2:
        print("usage: @DRIVER@ chassis node <config.json>", file=sys.stderr)
        return 2
    try:
        with open(argv[1]) as f:
            p = load_params(json.load(f))
    except (OSError, ValueError) as e:
        print("[@DRIVER@] bad config %s: %s" % (argv[1], e), file=sys.stderr)
        return 2
    link = Link()
    try:
        link.open(p["port"])
    except (OSError, ValueError) as e:
        print("[@DRIVER@] cannot open %s: %s" % (p["port"], e), file=sys.stderr)
        return 2

    import numpy as np
    import pyarrow as pa
    from dora import Node

    core = Core(p)
    failed = [0]

    def send(outs):
        for o in outs:
            if not link.send(o):
                failed[0] += 1
                if failed[0] % 100 == 1:
                    print("[@DRIVER@] send to the base failed (%d so far)" % failed[0], file=sys.stderr)

    flag = {"signal": False}

    def on_signal(*_):
        flag["signal"] = True
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    print("[@DRIVER@] %s: port %s; DISARMED (listening only)" % (argv[1], p["port"]), flush=True)
    why = "stream_end"
    try:
        node = Node()
        for ev in node:
            if flag["signal"]:
                break
            typ, t = ev["type"], time.monotonic()
            if typ == "STOP":
                why = "stop"
                break
            if typ in ("INPUT_CLOSED", "NODE_FAILED"):
                core.on_upstream_lost(t)
                continue
            if typ != "INPUT":
                continue
            iid = ev["id"]
            if iid == "tick":
                link.poll(core.base, t)
                outs, state = core.tick(t)
                send(outs)
                if state is not None:
                    state["timestamp"] = time.time()
                    node.send_output("state", pa.array(np.frombuffer(json.dumps(state).encode(), np.uint8)))
            elif iid == "estop":                 # a malformed estop is an e-stop (contract): never dropped
                core.on_estop(t, parse_estop(_bytes(ev["value"])))
            elif iid == "cmd_vel":
                vw = parse_cmd_vel(_bytes(ev["value"]))
                if vw is not None:
                    core.on_cmd_vel(t, *vw)
            elif iid == "arm":
                arm = parse_arm(_bytes(ev["value"]))
                if arm is not None:
                    send(core.on_arm(t, arm))
        if flag["signal"]:
            why = "signal"
        # the way out: the dataflow's ticks are gone, so the stop sequence is ticked here, then the last resort
        if core.on_stop(time.monotonic()):
            t_end = time.monotonic() + p["stop_hold_s"] + STOP_SLACK_S
            while core.mode == "stopping" and time.monotonic() < t_end:
                t = time.monotonic()
                link.poll(core.base, t)
                send(core.tick(t)[0])
                if core.mode != "stopping":
                    break
                time.sleep(TICK_S)
            send(core.final_outs(time.monotonic()))
        print("[@DRIVER@] stopped (%s), %d failed sends" % (why, failed[0]), flush=True)
        return 0
    finally:
        link.close()
