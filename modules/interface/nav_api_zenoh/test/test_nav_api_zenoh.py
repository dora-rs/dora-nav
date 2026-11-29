"""nav_api_zenoh's Gateway: token, rate limit, arm / release refused, forwarding (no Zenoh, no dora)."""
import json
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import nav_api_zenoh as gz  # noqa: E402


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def gateway(token="s3cret", per_s=2.0, fail=False):
    sent, clock = [], Clock()

    def forward(cmd, fields):
        if fail:
            raise RuntimeError("no reply")
        sent.append((cmd, fields))
        return {"v": 1, "id": fields.get("id"), "cmd": cmd, "result": "ok", "reason": "", "ok": True}
    return gz.Gateway(token, forward, clock, per_s, token_why="" if token else "missing"), sent, clock


def req(**kw):
    return json.dumps(kw).encode()


def test_token_commands_need_the_token_and_it_is_never_forwarded():
    g, sent, _ = gateway()
    for cmd in ("goal", "cancel", "initialpose", "status"):
        assert g.handle(req(cmd=cmd, id="a"))["result"] == "bad_token"
        assert g.handle(req(cmd=cmd, id="a", token="wrong"))["result"] == "bad_token"
    assert sent == []
    r = g.handle(req(cmd="status", id="s1", token="s3cret"))
    assert r["result"] == "ok" and r["id"] == "s1"
    assert sent == [("status", {"id": "s1"})]                       # the token stays in the gateway


def test_estop_and_disarm_need_no_token_and_no_rate_limit():
    g, sent, _ = gateway()
    for _ in range(5):
        assert g.handle(req(cmd="estop"))["result"] == "ok"
        assert g.handle(req(cmd="disarm"))["result"] == "ok"
    assert [c for c, _ in sent] == ["estop", "disarm"] * 5
    closed, sent2, _ = gateway(token=None)                          # even with no usable token on the robot
    assert closed.handle(req(cmd="estop"))["result"] == "ok"
    assert closed.handle(req(cmd="goal", x=1, y=1, token="x"))["result"] == "disabled"


def test_arm_and_release_never_leave_the_gateway():
    g, sent, _ = gateway()
    for cmd in ("arm", "release"):
        assert g.handle(req(cmd=cmd, token="s3cret"))["result"] == "not_allowed"
    assert sent == []


def test_goal_rate_limit_burst_two_then_refill():
    g, sent, clock = gateway(per_s=2.0)
    got = [g.handle(req(cmd="goal", x=1, y=2, token="s3cret"))["result"] for _ in range(3)]
    assert got == ["ok", "ok", "rate_limited"]
    clock.t = 0.5                                                   # 2/s: one more after 0.5 s
    assert g.handle(req(cmd="initialpose", x=1, y=2, yaw=0, token="s3cret"))["result"] == "ok"
    assert g.handle(req(cmd="status", token="s3cret"))["result"] == "ok"   # status is not rate limited


@pytest.mark.parametrize("raw", [b"", b"{junk", b"[]", req(x=1), req(cmd="fly", token="s3cret"), b"x" * 2000])
def test_bad_requests(raw):
    g, sent, _ = gateway()
    assert g.handle(raw)["result"] == "bad_request" and sent == []


def test_no_reply_from_nav_command_is_unavailable():
    g, _, _ = gateway(fail=True)
    r = g.handle(req(cmd="estop", id="e1"))
    assert r["result"] == "unavailable" and not r["ok"] and r["id"] == "e1"


def test_read_token(tmp_path):
    p = tmp_path / "tok"
    assert gz.read_token(str(p))[0] is None                         # missing
    p.write_text("  abc \n")
    os.chmod(str(p), 0o644)
    tok, why = gz.read_token(str(p))
    assert tok is None and "chmod 600" in why                       # readable by others
    os.chmod(str(p), 0o600)
    assert gz.read_token(str(p)) == ("abc", "")
    p.write_text("\n")
    assert gz.read_token(str(p))[0] is None                         # empty
