"""sim_truth: the simulator's truth stands in for localization in L2 (nav modules P2), as the idle sim_mission did."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(REPO, "tools", "profile"))
import sim_truth as st  # noqa: E402

STATES = {"WAIT_DATA", "RELOCALIZING", "CONVERGING", "TRACKING", "FAILED"}


def _ticks(t_end=1.0, dt=0.05):
    loc, out = st.TruthLoc(), []
    for i in range(int(round(t_end / dt)) + 1):
        out += loc.on_tick(i * dt)
    return out


def test_first_tick_sends_trust_and_state():
    assert [o for o, _ in st.TruthLoc().on_tick(0.0)] == ["trust", "state"]


def test_trust_every_100ms_state_every_500ms():
    out = _ticks()
    assert sum(o == "trust" for o, _ in out) == 11 and sum(o == "state" for o, _ in out) == 3


def test_messages_are_the_contract_types():
    from profile_lib.types import load_types
    types = load_types([REPO])
    assert types["loc.trust/v1"]["encoding"] == "json" and types["loc.state/v1"]["encoding"] == "json"
    for out, msg in _ticks():
        if out == "trust":          # docs/LOCALIZATION_CONTRACT.md: {"timestamp", "status": 0|2, "reason"}
            assert set(msg) == {"timestamp", "status", "reason"} and msg["status"] == 0
        else:                       # {"timestamp", "state", "reason"}, state one of the five
            assert set(msg) == {"timestamp", "state", "reason"} and msg["state"] in STATES
        assert isinstance(msg["timestamp"], float)


def test_sim_truth_is_sim_only():
    from profile_lib.layout import Layout
    from profile_lib.modules import load_module, sim_only
    from profile_lib.types import load_types
    m = load_module(Layout(REPO), "sim_truth", load_types([REPO]))
    assert m["role"] == "localization" and sim_only(m)
    assert {k: v["from"] for k, v in m["provides"].items()} == {
        "localization.pose": "sim_truth/pose", "localization.trust": "sim_truth/trust",
        "localization.state": "sim_truth/state"}
