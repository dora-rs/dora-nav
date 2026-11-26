"""L2 pure part: Studio stream expectations and the sim bridge config, derived from the profile's bridge.json."""
import copy
import json
import os
import tempfile

import pytest

import render
from conflib import sim_checks as sc

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
FIXTURE = os.path.join(os.path.dirname(__file__), "fixtures", "studio_replay_expect.json")


@pytest.fixture(scope="module")
def bridge_cfg():
    with tempfile.TemporaryDirectory() as out:
        _gen, files, _rid = render.render_outputs(REPO, "tracer_mini", "garage_20261121", {}, configs_only=True,
                                                  out_dir=out)
        text = dict(files)[os.path.join(os.path.abspath(out), "bridge.json")]
    return json.loads(text)


def strip(d):
    return {k: v for k, v in d.items() if not k.startswith("_")}


def test_live_expect_equals_studio_golden(bridge_cfg):
    with open(FIXTURE) as f:
        golden = strip(json.load(f))
    got = sc.derive_expect(bridge_cfg, sc.LIVE_WIRED)
    assert got["max_total_bytes_per_s"] == golden["max_total_bytes_per_s"]
    assert set(got["entities"]) == set(golden["entities"])
    for name, want in golden["entities"].items():
        have = got["entities"][name]
        assert set(have) == set(want), name
        for k, v in want.items():
            if isinstance(v, float):
                assert abs(have[k] - v) <= 1e-9, (name, k)
            else:
                assert have[k] == v, (name, k)


def test_sim_expect_has_no_sensor_cloud(bridge_cfg):
    ents = sc.derive_expect(bridge_cfg, sc.SIM_WIRED)["entities"]
    assert "sensors/cloud" not in ents
    assert "map/cloud" in ents


def test_sim_bridge_config(bridge_cfg):
    before = copy.deepcopy(bridge_cfg)
    cfg = sc.sim_bridge_config(bridge_cfg, 7452, 19997, "/w/tok", sc.SIM_WIRED)
    assert cfg["listen"] == ["tcp/127.0.0.1:7452"]            # final fix wave 2, G7: loopback only
    assert cfg["cmd"]["forward"] == "127.0.0.1:19997"
    assert cfg["cmd"]["goal_enabled"] is True
    assert cfg["cmd"]["token_file"] == "/w/tok"
    assert "cloud" not in cfg["inputs"] and "chassis" not in cfg["inputs"]
    assert set(cfg["inputs"]) == sc.SIM_WIRED
    assert cfg["robot_id"] == "tracer"
    assert cfg["footprint"] == bridge_cfg["footprint"]
    assert bridge_cfg == before, "input must not be mutated"


def test_rates_follow_config(bridge_cfg):
    cfg = copy.deepcopy(bridge_cfg)
    cfg["rates_hz"]["scan"] = 20
    ents = sc.derive_expect(cfg, sc.LIVE_WIRED)["entities"]
    assert abs(ents["sensors/scan"]["max_hz"] - 22.0) <= 1e-9


def test_missing_keys_use_bridge_defaults(bridge_cfg):
    cfg = {k: v for k, v in bridge_cfg.items() if k not in ("rates_hz", "cloud_max_points", "map_cloud_max_points")}
    ents = sc.derive_expect(cfg, sc.LIVE_WIRED)["entities"]
    assert ents["sensors/cloud"]["max_points"] == 5000
    assert ents["map/cloud"]["max_points"] == 50000
    assert abs(ents["robot/pose"]["max_hz"] - 22.0) <= 1e-9


def test_unwired_and_unmapped_entities_dropped(bridge_cfg):
    cfg = {k: v for k, v in bridge_cfg.items() if k not in ("map_yaml", "map_pcd")}
    ents = sc.derive_expect(cfg, sc.SIM_WIRED - {"path", "goal"})["entities"]
    for gone in ("map/grid", "map/cloud", "nav/plan", "nav/goal"):
        assert gone not in ents
    assert "nav/status" in ents


def test_allow_event_publishes_raises_only_that_cap(bridge_cfg):
    exp = sc.derive_expect(bridge_cfg, sc.SIM_WIRED)
    before = copy.deepcopy(exp)
    got = sc.allow_event_publishes(exp, "nav/goal", 6, 90.0)
    assert abs(got["entities"]["nav/goal"]["max_hz"] - (0.55 + 6 / 90.0)) <= 1e-9
    assert {k: v for k, v in got["entities"].items() if k != "nav/goal"} == \
        {k: v for k, v in exp["entities"].items() if k != "nav/goal"}
    assert got["max_total_bytes_per_s"] == exp["max_total_bytes_per_s"]
    assert exp == before, "input must not be mutated"


def test_allow_event_publishes_nothing_to_raise(bridge_cfg):
    exp = sc.derive_expect(bridge_cfg, sc.SIM_WIRED - {"goal"})
    assert "nav/goal" not in exp["entities"]
    assert sc.allow_event_publishes(exp, "nav/goal", 6, 90.0) == exp           # not expected: unchanged
    full = sc.derive_expect(bridge_cfg, sc.SIM_WIRED)
    assert sc.allow_event_publishes(full, "nav/goal", 0, 90.0) == full          # no events: unchanged
    with pytest.raises(ValueError):
        sc.allow_event_publishes(full, "nav/goal", 2, 0)
