#!/usr/bin/env python3
"""Fake ref_ackermann base: the conformance double of the Ackermann reference kit (robots/ref_ackermann).

It speaks the made-up ref_ackermann TEST protocol (ackermann_can.py), which matches no real hardware: this is never a
stand-in for a real car. It plays the base on a virtual SocketCAN interface (--iface vcan*; any other is refused, exit
2). stdin: JSON-line commands; stdout: JSON-line events, each with "t": time.monotonic(). FakeAckermannBase holds the
logic only (no sockets, no clock); main() does the I/O (as fake_tracer_base.py).

events (stdout)  {"kind":"ready"}; {"kind":"motion","v","steer"} for every 0x6A1 command, the received values as they
                 are (m/s, rad; never clamped for the driver, whatever enable says: the checks judge what the driver
                 sent); {"kind":"mode","mode":"command"|"standby"} for every 0x6A2; {"kind":"ack","cmd"} after each
                 command took effect
commands (stdin) {"cmd":"event","name":"base_silent"|"rc_override"|"base_fault","on":bool},
                 {"cmd":"not_ready","name":"no_feedback"|"low_battery","on":bool}, {"cmd":"quit"}
the base         0x6B1 (v, steer of the last command) at 50 Hz and 0x6B2 (control_mode, fault, battery, count) at 5 Hz;
                 base_silent / no_feedback: neither; rc_override: control_mode 2 (remote) until it ends, whatever mode
                 the driver asks for, then standby; base_fault: fault 1; low_battery: 20.0 V instead of 26.0 V"""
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
import ackermann_can as ac  # noqa: E402

MOTION_PERIOD_S = 0.02
STATE_PERIOD_S = 0.2
BATTERY_V, LOW_BATTERY_V = 26.0, 20.0


def _advance(deadline, t, period):
    """Next deadline: previous deadline + period (no drift); re-sync to t if over a period late."""
    if deadline is None or t - deadline >= period:
        return t + period
    return deadline + period


class FakeAckermannBase:
    def __init__(self):
        self.control_mode = ac.CONTROL_STANDBY
        self.fault = 0
        self.battery_v = BATTERY_V
        self.feedback_on = True
        self.remote = False
        self.last_v = 0.0
        self.last_steer = 0.0
        self.quit = False
        self._count = 0
        self._next_motion = None
        self._next_state = None

    def on_frame(self, can_id, data, t):
        try:
            if can_id == ac.MOTION_CMD_ID:
                v, steer, _enable = ac.decode_motion_cmd(data)
                self.last_v, self.last_steer = v, steer
                return [{"kind": "motion", "v": v, "steer": steer}]
            if can_id == ac.MODE_ID:
                mode = ac.decode_mode(data)
                if mode == 0:
                    if not self.remote:
                        self.control_mode = ac.CONTROL_STANDBY
                    return [{"kind": "mode", "mode": "standby"}]
                if mode == 1:
                    if not self.remote:
                        self.control_mode = ac.CONTROL_COMMAND
                    return [{"kind": "mode", "mode": "command"}]
        except ValueError:             # a short frame: not a command of this protocol
            pass
        return []

    def on_command(self, cmd, t):
        if not isinstance(cmd, dict):
            return []
        name, on = cmd.get("name"), bool(cmd.get("on"))
        kind = cmd.get("cmd")
        if kind == "quit":
            self.quit = True
        elif name == "rc_override":
            self.remote = on
            self.control_mode = ac.CONTROL_REMOTE if on else ac.CONTROL_STANDBY
        elif name == "base_fault":
            self.fault = 1 if on else 0
        elif name in ("base_silent", "no_feedback"):
            self.feedback_on = not on
        elif name == "low_battery":
            self.battery_v = LOW_BATTERY_V if on else BATTERY_V
        return [{"kind": "ack", "cmd": kind}]

    def periodic(self, t):
        if not self.feedback_on:
            return []
        out = []
        if self._next_motion is None or t >= self._next_motion:
            self._next_motion = _advance(self._next_motion, t, MOTION_PERIOD_S)
            out.append((ac.MOTION_STATE_ID, ac.encode_motion_state(self.last_v, self.last_steer)))
        if self._next_state is None or t >= self._next_state:
            self._next_state = _advance(self._next_state, t, STATE_PERIOD_S)
            self._count = (self._count + 1) & 0xFF
            out.append((ac.SYSTEM_STATE_ID, ac.encode_system_state(self.control_mode, self.fault, self.battery_v,
                                                                   self._count)))
        return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="vcan0", help="a virtual CAN interface (vcan*): never a real link")
    args = ap.parse_args(argv)
    if not args.iface.startswith("vcan"):    # a stand-in for the base must never talk on a real CAN bus
        print("fake_ackermann_base: refusing --iface %r: the double runs on a vcan interface only" % args.iface,
              file=sys.stderr)
        return 2

    try:
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        sock.bind((args.iface,))
    except (OSError, AttributeError) as e:
        print(f"fake_ackermann_base: cannot open CAN interface {args.iface}: {e}", file=sys.stderr)
        return 2

    base = FakeAckermannBase()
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
                sock.send(ac.pack_frame(cid, data))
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
                    cid, data = ac.unpack_frame(sock.recv(16))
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
