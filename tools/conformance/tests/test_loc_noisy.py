"""The noisy-truth test localization module (fixtures/loc_noisy_pkg, nav modules P2): the stand-in localization that
proves L1-loc and L2 with a module in the loop work, before a real 2D localization is put through them."""
import json
import math
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
FIX = os.path.join(HERE, "fixtures", "loc_noisy_pkg")
sys.path.insert(0, os.path.join(FIX, "nodes"))
from noisy_truth_loc import NoisyTruthLoc  # noqa: E402


def _truth(t):
    return {"header": {"timestamp": t}, "pose": {"position": {"x": 0.2 * t, "y": 0.0, "z": 0.0},
                                                 "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}}}


def _drive(loc, t0, t1, scans=True):
    """10 Hz scans and truth, a tick every 0.1 s: [(t, output, message)]."""
    out, t = [], t0
    while t <= t1 + 1e-9:
        loc.on_truth(t, _truth(t))
        if scans:
            loc.on_scan(t)
        out += [(t, o, m) for o, m in loc.on_tick(t)]
        t = round(t + 0.1, 6)
    return out


def test_states_in_order_and_trust_only_when_tracking():
    out = _drive(NoisyTruthLoc(), 0.0, 3.0)
    states = [m["state"] for _, o, m in out if o == "state"]
    seen = [s for i, s in enumerate(states) if i == 0 or s != states[i - 1]]
    assert seen == ["RELOCALIZING", "CONVERGING", "TRACKING"]
    for t, o, m in out:
        if o == "trust":
            tracking = [s for tt, oo, s in out if oo == "state" and tt == t][0]["state"] == "TRACKING"
            assert (m["status"] == 0) == tracking, (t, m)
    assert sum(o == "pose" for _, o, _ in out) >= 25          # one per scan once there is truth


def test_initialpose_goes_back_to_relocalizing_within_one_scan():
    loc = NoisyTruthLoc()
    _drive(loc, 0.0, 2.0)
    loc.on_initialpose(2.05)
    out = _drive(loc, 2.1, 2.1)
    assert [m["state"] for _, o, m in out if o == "state"] == ["RELOCALIZING"]
    assert [m["status"] for _, o, m in out if o == "trust"] == [2]


def test_silent_when_scans_stop():
    loc = NoisyTruthLoc()
    _drive(loc, 0.0, 2.0)
    assert _drive(loc, 2.6, 3.6, scans=False) == []          # 0.5 s after the last scan: nothing at all


def test_pose_noise_is_seeded_and_bounded():
    def errors(seed):
        loc, e = NoisyTruthLoc(seed=seed), []
        for i in range(1000):
            t = 0.1 * i
            loc.on_truth(t, _truth(t)); loc.on_scan(t)
            for o, m in loc.on_tick(t):
                if o == "pose":
                    e.append(math.hypot(m["pose"]["position"]["x"] - 0.2 * t, m["pose"]["position"]["y"]))
        return e
    a, b = errors(3), errors(3)
    assert a == b and len(a) > 900
    assert sorted(a)[int(0.99 * len(a))] < 0.08


def test_fixture_package_renders(tmp_path):
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    r = subprocess.run([sys.executable, os.path.join(REPO, "tools", "profile", "render.py"), "--robot", "twod_noisy",
                        "--site", "garage_20261121", "--package", FIX, "--workspace", str(tmp_path / "ws")],
                       capture_output=True, text=True, env=env, timeout=120)
    assert r.returncode == 0, r.stdout + r.stderr
    flow = open(tmp_path / "ws" / "apps" / "twod_noisy" / "twod-noisy-nav.gen.yml").read()
    assert "noisy_truth_loc.py" in flow and "front2d/scan" in flow
    r = subprocess.run([sys.executable, os.path.join(REPO, "tools", "conformance", "run.py"), "check", "--robot",
                        "twod_noisy", "--site", "garage_20261121", "--level", "0", "--package", FIX, "--workspace",
                        str(tmp_path / "ws")], capture_output=True, text=True, env=env, timeout=300)
    assert r.returncode == 0, r.stdout[-2000:] + r.stderr[-2000:]
    assert "FAIL" not in r.stdout and "level: L0" in r.stdout, r.stdout[-2000:]
