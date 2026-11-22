"""nav_command: the loopback-only UDP entry for human commands (Plan 7 design §4.5: arm only from a person)."""
import json
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import nav_command as nc  # noqa: E402


def cmd(**kw):
    return json.dumps(kw).encode()


def test_parse_each_command():
    assert nc.parse_command(cmd(cmd="arm")) == [("arm", {"arm": True})]
    assert nc.parse_command(cmd(cmd="disarm")) == [("arm", {"arm": False})]
    assert nc.parse_command(cmd(cmd="estop")) == [("estop", {"estop": True})]
    [(out, g)] = nc.parse_command(cmd(cmd="goal", x=1.5, y=1.5, yaw=0.0, id="Q"))
    assert out == "goal" and g == {"id": "Q", "source": "user", "x": 1.5, "y": 1.5, "yaw": 0.0}
    [(out, p)] = nc.parse_command(cmd(cmd="initialpose", x=0.5, y=0.0, yaw=math.pi / 6))
    assert out == "initialpose"
    assert p["header"]["frame_id"] == "map" and isinstance(p["header"]["timestamp"], float)
    assert p["pose"]["position"] == {"x": 0.5, "y": 0.0, "z": 0.0}
    q = p["pose"]["orientation"]
    assert abs(q["z"] - math.sin(math.pi / 12)) < 1e-12 and abs(q["w"] - math.cos(math.pi / 12)) < 1e-12


def test_goal_without_yaw_or_id():
    [(out, g)] = nc.parse_command(cmd(cmd="goal", x=1, y=2))
    assert out == "goal" and "yaw" not in g and g["id"].startswith("g") and g["source"] == "user"


def test_bad_json_ignored():
    assert nc.parse_command(b"{not json") == []
    assert nc.parse_command(cmd(cmd="fly")) == []
    assert nc.parse_command(b"[1, 2]") == []


def test_goal_needs_xy():
    assert nc.parse_command(cmd(cmd="goal", x=1.0)) == []
    assert nc.parse_command(cmd(cmd="goal", x="a", y=1.0)) == []
    assert nc.parse_command(cmd(cmd="initialpose", x=1.0, y=2.0)) == []  # an initial pose needs a heading


def test_estop_release_maps_to_estop_false():
    assert nc.parse_command(cmd(cmd="release")) == [("estop", {"estop": False})]


def test_binds_loopback_only():
    s = nc.make_socket(0)
    try:
        assert s.getsockname()[0] == "127.0.0.1"
    finally:
        s.close()


def test_hostile_datagrams_dropped_not_raised():
    # review I2: one datagram used to kill the node (and with it disarm / estop)
    assert nc.parse_command(b'{"cmd":"goal","x":' + b"9" * 400 + b',"y":0}') == []    # OverflowError in isfinite
    assert nc.parse_command(b"[" * 3000) == []                                          # RecursionError in json
    assert nc.parse_command(b'{"cmd":"initialpose","x":1e400,"y":0,"yaw":0}') == []    # inf


def _pair():
    import socket
    srv = nc.make_socket(0)
    cli = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cli.bind(("127.0.0.1", 0))
    cli.settimeout(1.0)
    return srv, cli


def test_drain_emits_and_replies_to_each_datagram():
    import time
    srv, cli = _pair()
    try:
        cli.sendto(cmd(cmd="arm"), srv.getsockname())
        cli.sendto(b"{junk", srv.getsockname())
        time.sleep(0.05)
        got = []
        nc.drain(srv, lambda out, payload: got.append((out, payload)))
        assert got == [("arm", {"arm": True})]
        assert json.loads(cli.recv(4096)) == {"ok": True, "outputs": ["arm"]}
        assert json.loads(cli.recv(4096)) == {"ok": False, "outputs": []}
    finally:
        srv.close(); cli.close()


def test_drain_does_not_reply_when_emit_fails():
    # a command that did not reach the dataflow must not be acknowledged
    import socket
    import time
    srv, cli = _pair()
    try:
        cli.sendto(cmd(cmd="estop"), srv.getsockname())
        time.sleep(0.05)

        def boom(out, payload):
            raise RuntimeError("send_output failed")
        try:
            nc.drain(srv, boom)
        except RuntimeError:
            pass
        cli.settimeout(0.2)
        try:
            cli.recv(4096)
            assert False, "acknowledged a command that was not delivered"
        except socket.timeout:
            pass
    finally:
        srv.close(); cli.close()


def _ctl():
    import importlib.util
    p = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "..", "..", "tools", "tracer_ctl.py")
    spec = importlib.util.spec_from_file_location("tracer_ctl", p)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


def test_tracer_ctl_reports_no_reply():
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()                                         # nothing listens there now
    assert _ctl().send_command({"cmd": "estop"}, port, timeout=0.3) is None


def test_tracer_ctl_returns_the_reply():
    import threading
    srv = nc.make_socket(0)
    srv.setblocking(True)
    srv.settimeout(2.0)

    def answer():
        raw, addr = srv.recvfrom(4096)
        srv.sendto(json.dumps({"ok": True, "outputs": ["estop"]}).encode(), addr)
    th = threading.Thread(target=answer)
    th.start()
    try:
        assert _ctl().send_command({"cmd": "estop"}, srv.getsockname()[1], timeout=1.0) == {"ok": True, "outputs": ["estop"]}
    finally:
        th.join(); srv.close()
