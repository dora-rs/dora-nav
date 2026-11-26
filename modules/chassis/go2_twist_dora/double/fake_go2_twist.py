#!/usr/bin/env python3
"""Hardware double for go2_twist: a fake Unitree Go2 sport service (conformance kit, docs/ROBOT_KIT.md).

Started by run_fake_go2.sh (robots/_drivers/go2_twist.yaml, double:) with the system Python 3.10, ROS Humble and the
Unitree message packages, on loopback (cyclonedds_lo.xml) and a test DDS domain (--domain, never the Go2's 0).
It plays what the real Go2 does on its DDS link (facts: ~/Public/go2_project/docs/go2-hardware-link-brief.md §3, §4,
observed read-only 2026-11-26):
  /lf/sportmodestate  20 Hz, error_code 100 while it can walk (mode and gait_type always 0), body_height ~0.32
  /lf/lowstate        bms_state.soc, ~20 Hz (the observer kept one per 0.5 s; those came 0.50-0.57 s apart)
  /wirelesscontroller only while someone operates the remote: ~20 Hz, then 10 all-zero frames (~0.45 s), then
                      nothing (each of the 12 releases in the record)
  /api/sport/request  read best-effort, keep-last 1 (requests can be lost): Move 1008 {"x","y","z"} and StopMove 1003
                      are motion; anything else is noted on stderr and is not motion
It never checks what the driver should do; it reports what reached the robot.

The test tool sees only stdin and stdout.
stdin, JSON lines:
  {"cmd": "event", "name": "base_silent"|"rc_override"|"base_fault", "on": bool}   raise / clear a hardware event
  {"cmd": "not_ready", "name": "no_feedback"|"low_battery", "on": bool}            the robot reports not ready
  {"cmd": "quit"}                                                                  leave
Every command is answered with {"kind": "ack", "cmd": <the cmd>} AFTER it took effect.
stdout, JSON lines, each with "t": time.monotonic() (one clock for the whole host):
  {"kind": "ready"}                                   once, when the fake Go2 is on the link
  {"kind": "motion", "v": m/s, "w": rad/s, "api": id} a Move (x, z; api 1008) or a StopMove (0, 0; api 1003)
                                                      reached the robot ("api" tells StopMove from Move(0, 0, 0) in
                                                      the logs; the tool reads only v, w). A Move with a lateral speed
                                                      also carries "y" (no protocol field; the driver must never send one)
  {"kind": "ack", "cmd": ...}
The events, as the Go2 shows them:
  base_silent  the robot's reports stop (all three topics); requests still arrive
  rc_override  someone pushes the left stick forward: /wirelesscontroller ly 0.6 at 20 Hz; off: 10 all-zero frames
  base_fault   error_code 1002 (locked standing: stands, does not walk); off: 100 again (as after START)
  no_feedback  as base_silent (the not-ready state of C10)
  low_battery  soc 5 %; off: 80 %
FakeHardware is logic only (no ROS, no clock, no I/O) and is unit-tested with the system python3; main() does the
I/O and imports rclpy.
"""
import argparse
import json
import math
import os
import signal
import sys
import threading
import time
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
TEST_XML = os.path.join(HERE, "cyclonedds_lo.xml")

EVENTS = ("base_silent", "rc_override", "base_fault")
NOT_READY = ("no_feedback", "low_battery")
GO2_DOMAIN = 0                 # the robot's own DDS domain: never here

API_STOPMOVE = 1003            # sport_model.hpp
API_MOVE = 1008

SPORT_PERIOD_S = 0.05          # /lf/sportmodestate 20 Hz (observed: median gap 0.050 s, max 0.087 s)
LOW_PERIOD_S = 0.05            # /lf/lowstate ~20 Hz
RC_PERIOD_S = 0.05             # /wirelesscontroller ~20 Hz while operated
RC_RELEASE_FRAMES = 10         # all-zero frames after the stick is let go (10 in each of the 12 observed releases)
WALK_CODE = 100                # error_code: can walk
LOCKED_CODE = 1002             # error_code: locked standing (stands, does not walk)
STAND_HEIGHT_M = 0.32          # body_height standing (observed ~0.32; lying 0.07)
RC_STICK = 0.6                 # ly of a forward push (full push is 0.85-1.0)
SOC_OK, SOC_LOW = 80, 5        # %


def _advance(deadline, t, period):
    """Next deadline: previous deadline + period (no drift); re-sync to t if over a period late."""
    if deadline is None or t - deadline >= period:
        return t + period
    return deadline + period


def check_test_xml(text):
    """[] when the CycloneDDS XML keeps the link on loopback (only lo, no multicast, peers on 127.0.0.1 / ::1, no
    DDS Security), else the reasons."""
    try:
        root = ET.fromstring(text)
    except ET.ParseError as e:
        return ["not XML: %s" % e]
    why = []
    ifaces = [e.get("name") or e.get("address") for e in root.iter("NetworkInterface")]
    ifaces += [(e.text or "").strip() for e in root.iter("NetworkInterfaceAddress")]
    if not ifaces or any(i not in ("lo", "127.0.0.1") for i in ifaces):
        why.append("interfaces %r: only lo" % ifaces)
    mc = [(e.text or "").strip().lower() for e in root.iter("AllowMulticast")]
    if mc != ["false"]:
        why.append("AllowMulticast %r: must be false" % mc)
    peers = [e.get("address") or e.get("Address") for e in root.iter("Peer")]
    if not peers or any(p not in ("127.0.0.1", "::1", "localhost") for p in peers):
        why.append("peers %r: only 127.0.0.1" % peers)
    if any(True for _ in root.iter("Security")):
        why.append("has a Security section: the test link never uses the robot's certificates")
    return why


class FakeHardware:
    """The Go2 as seen on its DDS link. Methods return the stdout events (dicts without "t"); periodic() returns the
    messages to publish as (topic, fields)."""

    def __init__(self):
        self.error_code = WALK_CODE
        self.mode = 0
        self.gait_type = 0
        self.body_height = STAND_HEIGHT_M
        self.soc = SOC_OK
        self.silent = {"base_silent": False, "no_feedback": False}
        self.rc_on = False
        self.rc_release = 0
        self.vx = self.vy = self.wz = 0.0     # the motion the robot executes: the last Move / StopMove
        self.x = self.y = self.yaw = 0.0
        self.other_requests = []              # api ids that are no motion
        self.bad_requests = 0
        self.quit = False
        self._last_t = None
        self._next = {"sport": None, "low": None, "rc": None}

    # -- what the robot does --------------------------------------------------------------------------------------

    def reporting(self):
        return not any(self.silent.values())

    def walking(self):
        """It walks as requested only in the walk state and while nobody uses the remote (the sticks win)."""
        return self.error_code == WALK_CODE and not self.rc_on

    def _integrate(self, t):
        if self._last_t is not None and t > self._last_t and self.walking():
            dt = t - self._last_t
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            self.x += (self.vx * c - self.vy * s) * dt
            self.y += (self.vx * s + self.vy * c) * dt
            self.yaw = math.atan2(math.sin(self.yaw + self.wz * dt), math.cos(self.yaw + self.wz * dt))
        if self._last_t is None or t > self._last_t:
            self._last_t = t

    def on_request(self, api_id, parameter, t):
        """A /api/sport/request reached the robot."""
        self._integrate(t)
        if api_id == API_MOVE:
            try:
                p = json.loads(parameter)
                x, y, z = (float(p.get(k, 0.0)) for k in ("x", "y", "z"))
            except (ValueError, TypeError, AttributeError):
                self.bad_requests += 1
                return []
            if not all(math.isfinite(a) for a in (x, y, z)):
                self.bad_requests += 1
                return []
            self.vx, self.vy, self.wz = x, y, z
            ev = {"kind": "motion", "v": x, "w": z, "api": API_MOVE}
            if y != 0.0:
                ev["y"] = y
            return [ev]
        if api_id == API_STOPMOVE:
            self.vx = self.vy = self.wz = 0.0
            return [{"kind": "motion", "v": 0.0, "w": 0.0, "api": API_STOPMOVE}]
        self.other_requests.append(api_id)
        return []

    # -- the test tool's commands ---------------------------------------------------------------------------------

    def on_command(self, cmd, t):
        if not isinstance(cmd, dict):
            return []
        kind, name, on = cmd.get("cmd"), cmd.get("name"), bool(cmd.get("on"))
        if kind == "quit":
            self.quit = True
        elif kind == "event" and name in EVENTS:
            self.set_event(name, on)
        elif kind == "not_ready" and name in NOT_READY:
            self.set_not_ready(name, on)
        return [{"kind": "ack", "cmd": kind}]

    def set_event(self, name, on):
        if name == "base_silent":
            self.silent["base_silent"] = on
        elif name == "rc_override":
            if self.rc_on and not on:
                self.rc_release = RC_RELEASE_FRAMES
            self.rc_on = on
        elif name == "base_fault":
            self.error_code = LOCKED_CODE if on else WALK_CODE

    def set_not_ready(self, name, on):
        if name == "no_feedback":
            self.silent["no_feedback"] = on
        elif name == "low_battery":
            self.soc = SOC_LOW if on else SOC_OK

    # -- what the robot sends on its own --------------------------------------------------------------------------

    def _due(self, key, t, period):
        if self._next[key] is None or t >= self._next[key]:
            self._next[key] = _advance(self._next[key], t, period)
            return True
        return False

    def sport_fields(self):
        h = self.yaw / 2.0
        return {"error_code": self.error_code, "mode": self.mode, "gait_type": self.gait_type,
                "body_height": self.body_height, "position": [self.x, self.y, self.body_height],
                "velocity": [self.vx, self.vy, 0.0] if self.walking() else [0.0, 0.0, 0.0],
                "yaw_speed": self.wz if self.walking() else 0.0,
                "quaternion": [math.cos(h), 0.0, 0.0, math.sin(h)]}     # w, x, y, z

    def periodic(self, t):
        self._integrate(t)
        if not self.reporting():
            return []
        out = []
        if self._due("sport", t, SPORT_PERIOD_S):
            out.append(("sportmodestate", self.sport_fields()))
        if self._due("low", t, LOW_PERIOD_S):
            out.append(("lowstate", {"soc": self.soc}))
        if self.rc_on or self.rc_release > 0:
            if self._due("rc", t, RC_PERIOD_S):
                if self.rc_on:
                    out.append(("wirelesscontroller", {"lx": 0.0, "ly": RC_STICK, "rx": 0.0, "ry": 0.0, "keys": 0}))
                else:
                    self.rc_release -= 1
                    out.append(("wirelesscontroller", {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "keys": 0}))
        else:
            self._next["rc"] = None
        return out


# --- I/O ------------------------------------------------------------------------------------------------------------

def refuse(why):
    print("fake_go2_twist: refusing: %s" % why, file=sys.stderr)
    return 2


def main(argv=None):
    ap = argparse.ArgumentParser(description="fake Go2 sport service (conformance double)")
    ap.add_argument("--domain", type=int, required=True, help="the test link's DDS domain (never the Go2's 0)")
    ap.add_argument("--launcher", default="", help="run_fake_go2.sh, so the tool can find a left-over double")
    args = ap.parse_args(argv)
    # a stand-in for the robot must never be on the robot's link
    if args.domain == GO2_DOMAIN or not 1 <= args.domain <= 232:
        return refuse("--domain %d: a test domain in 1..232, never the Go2's %d" % (args.domain, GO2_DOMAIN))
    if os.environ.get("CYCLONEDDS_URI") != "file://" + TEST_XML:
        return refuse("CYCLONEDDS_URI is %r, not file://%s (start me with run_fake_go2.sh)"
                      % (os.environ.get("CYCLONEDDS_URI"), TEST_XML))
    with open(TEST_XML) as f:
        why = check_test_xml(f.read())
    if why:
        return refuse("%s: %s" % (TEST_XML, "; ".join(why)))

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from unitree_api.msg import Request
    from unitree_go.msg import LowState, SportModeState, WirelessController

    hw = FakeHardware()
    lock, out_lock, stop = threading.Lock(), threading.Lock(), threading.Event()

    def emit(ev):
        ev = dict(ev, t=time.monotonic())
        with out_lock:
            sys.stdout.write(json.dumps(ev) + "\n")
            sys.stdout.flush()

    rclpy.init(domain_id=args.domain)
    node = rclpy.create_node("fake_go2", enable_rosout=False, start_parameter_services=False)
    # the Go2's QoS (brief §3): it writes its reports reliable / volatile, its sport service reads best-effort,
    # volatile, keep-last 1
    out_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
    req_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
    pubs = {"sportmodestate": node.create_publisher(SportModeState, "/lf/sportmodestate", out_qos),
            "lowstate": node.create_publisher(LowState, "/lf/lowstate", out_qos),
            "wirelesscontroller": node.create_publisher(WirelessController, "/wirelesscontroller", out_qos)}
    msgs = {"sportmodestate": SportModeState(), "lowstate": LowState(), "wirelesscontroller": WirelessController()}

    def on_request(m):
        t = time.monotonic()
        with lock:
            n_other = len(hw.other_requests)
            evs = hw.on_request(int(m.header.identity.api_id), m.parameter, t)
            other = hw.other_requests[n_other:]
        for ev in evs:
            emit(ev)
        for api in other:
            print("fake_go2_twist: request api_id %d (no motion)" % api, file=sys.stderr)

    node.create_subscription(Request, "/api/sport/request", on_request, req_qos)

    def fill(topic, f):
        m = msgs[topic]
        if topic == "sportmodestate":
            now = time.time()
            m.stamp.sec, m.stamp.nanosec = int(now), int((now % 1.0) * 1e9)
            m.error_code, m.mode, m.gait_type = f["error_code"], f["mode"], f["gait_type"]
            m.body_height, m.yaw_speed = float(f["body_height"]), float(f["yaw_speed"])
            m.position = [float(x) for x in f["position"]]
            m.velocity = [float(x) for x in f["velocity"]]
            m.imu_state.quaternion = [float(x) for x in f["quaternion"]]
        elif topic == "lowstate":
            m.bms_state.soc = int(f["soc"])
        else:
            m.lx, m.ly, m.rx, m.ry = (float(f[k]) for k in ("lx", "ly", "rx", "ry"))
            m.keys = int(f["keys"])
        return m

    def read_stdin():
        try:
            for line in sys.stdin:
                try:
                    cmd = json.loads(line)
                except ValueError:
                    continue
                with lock:
                    evs = hw.on_command(cmd, time.monotonic())
                    quit_ = hw.quit
                for ev in evs:
                    emit(ev)
                if quit_:
                    break
        finally:
            stop.set()

    executor = SingleThreadedExecutor()
    executor.add_node(node)

    def spin_loop():
        while not stop.is_set():
            executor.spin_once(timeout_sec=0.05)

    spin = threading.Thread(target=spin_loop, daemon=True)
    spin.start()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    emit({"kind": "ready"})
    threading.Thread(target=read_stdin, daemon=True).start()
    try:
        while not stop.is_set():
            with lock:
                frames = hw.periodic(time.monotonic())
            for topic, f in frames:
                pubs[topic].publish(fill(topic, f))
            time.sleep(0.005)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        spin.join(timeout=1.0)       # rclpy goes down only once nothing spins any more
        executor.shutdown(timeout_sec=1.0)
        node.destroy_node()
        rclpy.try_shutdown()
        if hw.bad_requests:
            print("fake_go2_twist: %d malformed Move request(s)" % hw.bad_requests, file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
