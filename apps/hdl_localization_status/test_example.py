import math
import numpy as np
import pytest
import evaluate_truth as ev
from check import verify


def q(deg):
    a = math.radians(deg) / 2
    return np.array([math.cos(a), 0, 0, math.sin(a)])


def test_angle():
    a, b = q(179), q(-179)
    z = np.zeros(3)
    assert ev.errors(z, a, z, b)["yaw_deg"] == pytest.approx(2)
    assert ev.errors(z, a, z, -a)["yaw_deg"] == 0
    assert np.allclose(ev.slerp(a, -a, 0.5), a)
    truth = [dict(t=1, p=z, q=a), dict(t=3, p=z + 2, q=b)]
    times = [1, 3]
    p, r = ev.lookup(truth, times, 2, 2)
    assert np.allclose(p, z + 1) and abs(r[-1]) == pytest.approx(1)
    assert ev.lookup(truth, times, 2, 1) == "truth_gap"
    for t in [0, 4]:
        assert ev.lookup(truth, times, t, 3) == "outside_truth"


def test_rules(tmp_path):
    a = dict(
        t=1,
        key=(0, 1),
        p=np.zeros(3),
        q=q(0),
        frame=("map", "base", "scan"),
        scene="turn",
    )
    e = dict(
        a,
        seq=1,
        p=np.array([0, 0, 0.15]),
        q=q(5),
        validity="low_confidence",
        state="degraded",
    )
    run = lambda est: ev.evaluate([a], est, [a], 1, tmp_path)
    assert run([e]) == 0
    assert run([dict(e, q=q(5.001))]) == 6
    assert run([dict(e, p=np.array([0, 0, 0.151]))]) == 6
    assert run([]) == 4
    assert run([dict(e, state="lost")]) == 5
    assert run([dict(e, validity="invalid")]) == 5
    assert ev.evaluate([], [], [], 1, tmp_path) == 3
    with pytest.raises(ValueError):
        ev.evaluate([a], [], [], 1, tmp_path)
    for ref in [("map", "other", "scan"), ("map", "base", "wall")]:
        with pytest.raises(ValueError):
            run([dict(e, frame=ref)])
    with pytest.raises(ValueError):
        run([dict(e, key=(0, 2))])


def test_parse(tmp_path):
    p = tmp_path / "truth.csv"
    h = "stamp_ns,frame_id,child_frame,clock_domain,x_m,y_m,z_m,qw,qx,qy,qz\n"
    row = "1,map,base,scan,0,0,0,1,0,0,0\n"
    for value in [row * 2, row.replace(",1,", ",0,"), row.replace(",1,", ",nan,")]:
        p.write_text(h + value)
        with pytest.raises(ValueError):
            ev.read(p, "truth")
    p.write_text(h + row)
    assert len(ev.read(p, "truth")) == 1


def test_checker():
    h = dict(
        frame_id="none",
        source="hdl",
        header_seq=1,
        stamp_ns=1000000000,
        clock_domain="reset_message",
        validity="invalid",
        reason="reset_accepted",
    )
    s = dict(
        header=h,
        schema="hdl.localization_status/v1",
        event="reset",
        generation=1,
        processed=0,
        corrected=0,
        dropped=0,
        consecutive_skips=0,
        state="relocalizing",
        reason="reset_accepted",
        converged=False,
        fitness=None,
        correction="none",
    )

    def check():
        verify({"status": s}, "reset", 1, 0, 1, 0, 0, 0, False, 0.01)

    check()
    for key, value in [
        ("converged", 1),
        ("processed", 1),
        ("fitness", 0),
        ("generation", 0),
        ("state", "lost"),
    ]:
        old = s[key]
        s[key] = value
        with pytest.raises(AssertionError):
            check()
        s[key] = old
