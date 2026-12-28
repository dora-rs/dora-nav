"""Tests for static.rpp_safety migration to cmd_gate collision_monitor stop zone."""
from conflib.static_checks import _check_rpp


def _base_pp(**over):
    pp = {
        "use_collision_detection": True,
        "stop_zone": [[-0.4, -0.3], [0.4, -0.3], [0.4, 0.3], [-0.4, 0.3]],
        "path_timeout_s": 2.5,
        "scan_timeout_s": 1.0,
        "pose_timeout_s": 0.5,
    }
    pp.update(over)
    return pp


def _gate_with_stop(scan_timeout_s=1.0, zones=None):
    if zones is None:
        zones = [
            {
                "name": "stop",
                "action": "stop",
                "shape": "polygon",
                "polygon": [[-0.4, -0.3], [0.4, -0.3], [0.4, 0.3], [-0.4, 0.3]],
                "min_points": 4,
            }
        ]
    return {
        "collision_monitor": {
            "enabled": True,
            "scan_timeout_s": scan_timeout_s,
            "zones": zones,
        }
    }


def test_rpp_disabled_fails_without_gate_stop_zone():
    pp = _base_pp(use_collision_detection=False)
    res_none = _check_rpp(pp, cmd_gate=None)
    assert res_none.result == "FAIL"
    assert "use_collision_detection" in res_none.evidence

    res_off = _check_rpp(pp, cmd_gate={"stale_cmd_s": 0.5})
    assert res_off.result == "FAIL"
    assert "use_collision_detection" in res_off.evidence


def test_rpp_disabled_passes_when_gate_has_stop_zone_and_positive_scan_timeout():
    pp = _base_pp(use_collision_detection=False, stop_zone=[], scan_timeout_s=0.0)
    res = _check_rpp(pp, cmd_gate=_gate_with_stop(scan_timeout_s=1.0))
    assert res.result == "PASS", res.evidence

    # path_timeout_s and pose_timeout_s must still be enforced > 0
    pp_bad_path = _base_pp(use_collision_detection=False, scan_timeout_s=0.0, path_timeout_s=0.0)
    res_bad = _check_rpp(pp_bad_path, cmd_gate=_gate_with_stop(scan_timeout_s=1.0))
    assert res_bad.result == "FAIL"
    assert "path_timeout_s" in res_bad.evidence


def test_rpp_disabled_fails_when_gate_scan_timeout_is_zero():
    pp = _base_pp(use_collision_detection=False, scan_timeout_s=0.0)
    res = _check_rpp(pp, cmd_gate=_gate_with_stop(scan_timeout_s=0.0))
    assert res.result == "FAIL"
    assert "cmd_gate collision_monitor.scan_timeout_s must be > 0" in res.evidence


def test_rpp_disabled_fails_when_gate_has_only_slowdown_no_stop_zone():
    pp = _base_pp(use_collision_detection=False)
    slow_only = _gate_with_stop(
        scan_timeout_s=1.0,
        zones=[{"name": "slow", "action": "slowdown", "shape": "circle", "radius": 0.8, "slowdown_ratio": 0.5}],
    )
    res = _check_rpp(pp, cmd_gate=slow_only)
    assert res.result == "FAIL"
    assert "use_collision_detection" in res.evidence
