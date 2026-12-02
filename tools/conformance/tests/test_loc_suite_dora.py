"""L1-loc end to end (nav modules P2): make_dataset in the simulator, then the replay into the fixture's noisy-truth
module. Needs a dora coordinator (skipped without one, like test_recorder_replay) and the built sim2d."""
import os
import struct
import sys

import pytest

from conflib import dora_util, loc_suite
from conflib.report import EnvError

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
FIX = os.path.join(HERE, "fixtures", "loc_noisy_pkg")
SITE = "garage_20261121"
IDS = ("loc.pose_rate", "loc.trust_rate", "loc.state_rate", "loc.formats", "loc.converges", "loc.accuracy",
       "loc.initialpose", "loc.lost")


def _layout(tmp_path):
    from profile_lib.layout import Layout
    return Layout(REPO, [FIX], str(tmp_path / "ws"))


def _coordinator():
    try:
        dora_util.running()
    except EnvError as e:
        pytest.skip("no dora coordinator: %s" % e)


def test_l1loc_on_the_noisy_module_passes(tmp_path, monkeypatch):
    _coordinator()
    sys.path.insert(0, os.path.dirname(HERE))
    import make_dataset
    ds = tmp_path / "datasets"
    assert make_dataset.main(["--robot", "twod_noisy", "--site", SITE, "--package", FIX, "--workspace", str(tmp_path / "ws"),
                              "--out", str(ds / "garage_tour.navrec"), "--seconds", "20"]) == 0
    monkeypatch.setenv("NAV_DATASETS", str(ds))
    res = loc_suite.run_loc(_layout(tmp_path), "twod_noisy", SITE, str(tmp_path / "w"))
    assert {r.id: r.result for r in res} == {i: "PASS" for i in IDS}, [(r.id, r.result, r.evidence) for r in res]
    from navrec import read_records
    _, recs = read_records(str(tmp_path / "w" / "l1loc" / "l1loc_rec.navrec"))
    lag = [r.t - struct.unpack_from("<d", r.data, 0)[0] for r in recs if r.name == "scan"]   # Review Focus 5
    assert len(lag) > 100 and max(abs(x) for x in lag) < 0.5, (min(lag), max(lag))


def test_l1loc_bad_dataset_is_an_env_error(tmp_path, monkeypatch):    # Review Focus 3
    from navrec import Record, write_records
    ds = tmp_path / "datasets"
    ds.mkdir()
    write_records(str(ds / "garage_tour.navrec"), {"ports": {"truth": "pose.map_base/v1"}}, [Record(1.0, "truth", b"{}")])
    monkeypatch.setenv("NAV_DATASETS", str(ds))
    with pytest.raises(EnvError) as e:
        loc_suite.run_loc(_layout(tmp_path), "twod_noisy", SITE, str(tmp_path / "w"))
    assert "no port scan" in str(e.value) and "garage_tour.navrec" in str(e.value), str(e.value)


def test_l1loc_missing_dataset_is_an_env_error(tmp_path, monkeypatch):
    monkeypatch.setenv("NAV_DATASETS", str(tmp_path / "nothing"))
    with pytest.raises(EnvError) as e:
        loc_suite.run_loc(_layout(tmp_path), "twod_noisy", SITE, str(tmp_path / "w"))
    assert "is not there" in str(e.value) and "make_dataset.py" in str(e.value), str(e.value)


def test_l1loc_without_replay_gives_no_results(tmp_path):
    from profile_lib.layout import Layout
    assert loc_suite.run_loc(Layout(REPO), "tracer_mini", SITE, str(tmp_path / "w")) == []
