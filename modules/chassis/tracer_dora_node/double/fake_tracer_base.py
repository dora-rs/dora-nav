#!/usr/bin/env python3
"""Fake AgileX Tracer base for the conformance double.

Plays the chassis on a virtual SocketCAN interface (--iface vcan*; any other is
refused, exit 2). stdin: JSON-line commands; stdout: JSON-line events, each with
"t": time.monotonic(). FakeBase holds the logic only (no sockets, no clock);
main() does the I/O.
"""
import argparse
import json
import os
import select
import signal
import socket
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import tracer_can as tc  # noqa: E402

MOTION_PERIOD_S = 0.02
STATE_PERIOD_S = 0.2


def _advance(deadline, t, period):
    """Next deadline: previous deadline + period (no drift); re-sync to t if over a period late."""
    if deadline is None or t - deadline >= period:
        return t + period
    return deadline + period


class FakeBase:
    def __init__(self):
        self.control_mode = 0
        self.vehicle_state = 0
        self.error_code = 0
        self.battery_v = 26.0
        self.feedback_on = True
        self.last_v = 0.0
        self.last_w = 0.0
        self.quit = False
        self._rc = False
        self._count = 0
        self._next_motion = None
        self._next_state = None

    def on_frame(self, can_id, data, t):
        if can_id == tc.MOTION_CMD_ID:
            self.last_v, self.last_w = tc.decode_motion_cmd(data)
            return [{"kind": "motion", "v": self.last_v, "w": self.last_w}]
        if can_id == tc.MODE_CFG_ID:
            mode = tc.decode_mode(data)
            if mode == 0:
                self.control_mode = 0
                return [{"kind": "mode", "mode": "standby"}]
            if mode == 1:
                if self.control_mode != 3:
                    self.control_mode = 1
                return [{"kind": "mode", "mode": "command"}]
        return []

    def on_command(self, cmd, t):
        if not isinstance(cmd, dict):
            return []
        name, on = cmd.get("name"), bool(cmd.get("on"))
        kind = cmd.get("cmd")
        if kind == "quit":
            self.quit = True
        elif name == "rc_override":
            self._rc = on
            self.control_mode = 3 if on else 0
        elif name == "base_fault":
            self.vehicle_state = self.error_code = 1 if on else 0
        elif name in ("base_silent", "no_feedback"):
            self.feedback_on = not on
        elif name == "low_battery":
            self.battery_v = 20.0 if on else 26.0
        return [{"kind": "ack", "cmd": kind}]

    def periodic(self, t):
        if not self.feedback_on:
            return []
        out = []
        if self._next_motion is None or t >= self._next_motion:
            self._next_motion = _advance(self._next_motion, t, MOTION_PERIOD_S)
            out.append((tc.MOTION_STATE_ID, tc.encode_motion_state(self.last_v, self.last_w)))
        if self._next_state is None or t >= self._next_state:
            self._next_state = _advance(self._next_state, t, STATE_PERIOD_S)
            self._count = (self._count + 1) & 0xFF
            out.append((tc.SYSTEM_STATE_ID, tc.encode_system_state(
                self.vehicle_state, self.control_mode, self.battery_v,
                self.error_code, self._count)))
        return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="vcan0", help="a virtual CAN interface (vcan*): never the car's real link")
    args = ap.parse_args(argv)
    if not args.iface.startswith("vcan"):    # a stand-in for the base must never talk on a real CAN bus (R42)
        print("fake_tracer_base: refusing --iface %r: the double runs on a vcan interface only" % args.iface,
              file=sys.stderr)
        return 2

    try:
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        sock.bind((args.iface,))
    except (OSError, AttributeError) as e:
        print(f"fake_tracer_base: cannot open CAN interface {args.iface}: {e}", file=sys.stderr)
        return 2

    base = FakeBase()
    lock = threading.Lock()
    out_lock = threading.Lock()
    stop = threading.Event()

    def emit(ev):
        ev = dict(ev, t=time.monotonic())
        with out_lock:
            sys.stdout.write(json.dumps(ev) + "\n")
            sys.stdout.flush()

    def send(frames):
        for cid, data in frames:
            try:
                sock.send(tc.pack_frame(cid, data))
            except OSError:
                pass

    def read_stdin():
        try:
            for line in sys.stdin:
                line = line.strip()
                if not line:
                    continue
                try:
                    cmd = json.loads(line)
                except ValueError:
                    continue
                if not isinstance(cmd, dict):
                    continue
                with lock:
                    evs = base.on_command(cmd, time.monotonic())
                    quit_ = base.quit
                for ev in evs:
                    emit(ev)
                if quit_:
                    break
        finally:
            stop.set()

    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    emit({"kind": "ready"})
    threading.Thread(target=read_stdin, daemon=True).start()
    try:
        while not stop.is_set():
            r, _, _ = select.select([sock], [], [], 0.002)
            if r:
                try:
                    cid, data = tc.unpack_frame(sock.recv(16))
                except OSError:
                    continue
                with lock:
                    evs = base.on_frame(cid, data, time.monotonic())
                for ev in evs:
                    emit(ev)
            with lock:
                frames = base.periodic(time.monotonic())
            send(frames)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
