"""Tests of the @DRIVER@ contract logic (no dora, no hardware), scaffolded by Dora Nav tools/conformance/new_kit.py.
Add tests of the link's encoding and decoding next to these. The full contract is checked by Dora Nav's conformance
L1 against the double (tools/conformance/run.py check --level 1)."""
import math

import pytest

from @PYPKG@.core import ACKERMANN, Core, load_params, parse_arm, parse_cmd_vel, parse_estop


def params(**kw):
    cfg = {"port": "vcan0", "max_v": 0.3, "min_battery_v": 22.0}
    cfg.update({"max_reverse": 0.2, "wheelbase": 0.6, "max_steering_angle": 0.3} if ACKERMANN else {"max_w": 0.6})
    cfg.update(kw)
    return load_params(cfg)


def hear(core, t, battery=26.0, **kw):
    b = core.base
    b.heard_t, b.control_mode, b.command_mode, b.rc, b.fault, b.battery_v = t, 1, True, False, 0, battery
    for k, v in kw.items():
        setattr(b, k, v)


def test_boots_disarmed_and_refuses_without_the_base():
    c = Core(params())
    outs, st = c.tick(0.0)
    assert outs == [] and st["armed"] is False and st["reason"] == "boot" and "rc" not in st
    assert c.on_arm(0.0, True) == [] and c.reason == "arm_refused:no_base_state"


def test_arm_command_timeout_and_stop_sequence():
    c = Core(params())
    hear(c, 0.0)
    outs = c.on_arm(0.01, True)
    assert c.mode == "armed" and len(outs) == 1 and outs[0].kind == "mode" and outs[0].command
    c.on_cmd_vel(0.02, 0.2, 0.1)
    hear(c, 0.02)
    (o,), _ = c.tick(0.04)
    assert o.kind == "motion" and o.enable and o.v == pytest.approx(0.2)
    hear(c, 0.6)
    (o,), _ = c.tick(0.6)                                # cmd_vel 0.58 s old: zero
    assert o.v == 0.0 and o.x == 0.0
    c.on_arm(0.6, False)
    assert c.mode == "stopping" and c.reason == "disarm"
    (o,), _ = c.tick(0.62)
    assert o.kind == "motion" and not o.enable and o.v == 0.0
    (o,), _ = c.tick(1.11)                               # stop_hold_s over: standby
    assert o.kind == "mode" and not o.command and c.mode == "disarmed"
    assert c.tick(1.2)[0] == []


def test_caps():
    c = Core(params())
    assert c.convert(5.0, 0.0).v == pytest.approx(0.3)
    assert c.convert(-5.0, 0.0).v == (pytest.approx(-0.2) if ACKERMANN else 0.0)
    if ACKERMANN:
        assert c.convert(0.2, 9.0).x == pytest.approx(0.3)                  # steer capped
        assert c.convert(0.2, 0.1).x == pytest.approx(math.atan(0.6 * 0.1 / 0.2))
        z = c.convert(0.0, 0.2)                                             # no turning in place
        assert z.v == 0.0 and z.x == 0.0


def test_estop_and_refusals():
    c = Core(params())
    hear(c, 0.0)
    c.on_arm(0.0, True)
    c.on_estop(0.1, True)
    assert c.mode == "stopping" and c.reason == "estop"
    c.on_estop(0.2, False)
    hear(c, 0.7)
    c.tick(0.7)
    assert c.mode == "disarmed"
    c.on_estop(0.8, True)
    assert c.on_arm(0.8, True) == [] and c.reason == "arm_refused:estop"
    for kw, why in (({"rc": True}, "rc_mode"), ({"fault": 3}, "base_fault"), ({"battery": 20.0}, "low_battery")):
        d = Core(params())
        hear(d, 0.0, **kw)
        assert d.on_arm(0.0, True) == [] and d.reason == "arm_refused:" + why


def test_base_events_and_upstream():
    for setup, t, why in ((lambda c: setattr(c.base, "rc", True), 0.02, "rc_override"),
                          (lambda c: setattr(c.base, "fault", 1), 0.02, "base_fault"),
                          (lambda c: None, 1.5, "base_silent")):
        c = Core(params())
        hear(c, 0.0)
        c.on_arm(0.0, True)
        setup(c)
        c.tick(t)
        assert c.mode == "stopping" and c.reason == why
    c = Core(params())
    hear(c, 0.0)
    c.on_arm(0.0, True)
    c.on_upstream_lost(0.1)
    assert c.reason == "upstream_lost"
    d = Core(params())
    hear(d, 0.0)
    d.on_arm(0.0, True)
    assert d.on_stop(0.1) and len(d.final_outs(0.2)) == 4 and d.mode == "disarmed"
    assert not Core(params()).on_stop(0.0)


def test_state_cadence():
    c = Core(params())
    assert c.tick(0.0)[1] is not None
    assert c.tick(0.1)[1] is None
    assert c.tick(0.21)[1] is not None
    hear(c, 0.22)
    st = c.tick(0.22)[1]
    assert st["rc"] is False and st["battery_v"] == 26.0 and st["error_code"] == 0


def test_messages():
    assert parse_cmd_vel(b'{"linear":{"x":0.1}}') == (0.1, 0.0)
    assert parse_cmd_vel(b'{"linear":{"x":"x"}}') is None and parse_cmd_vel(b"") is None
    assert parse_arm(b'{"arm":true}') is True and parse_arm(b'{"arm":1}') is None
    assert parse_estop(b'{"estop":false}') is False
    for bad in (b"", b"x", b"{}", b'{"estop":0}'):
        assert parse_estop(bad) is True                  # a malformed e-stop is an e-stop


def test_config_bounds():
    with pytest.raises(ValueError):
        params(cmd_timeout_s=0.8)
    with pytest.raises(ValueError):
        load_params({"max_v": 0.3})                      # no port
