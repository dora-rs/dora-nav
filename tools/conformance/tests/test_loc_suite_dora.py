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
       "loc.initialpose", "loc.reconverges", "loc.lost")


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
    from navrec import read_records
    meta, _ = read_records(str(ds / "garage_tour.navrec"))
    assert meta.get("robot") == "twod_noisy" and meta.get("site") == SITE, meta      # final review I3
    assert not os.path.exists(str(ds / "garage_tour.navrec.partial"))               # final review I2: renamed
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


@pytest.mark.parametrize("robot,site,named", [("twod_noisy", "sim_elsewhere", "sim_elsewhere"),
                                              ("some_other_robot", SITE, "some_other_robot")])
def test_l1loc_skips_a_dataset_recorded_for_another_site_or_robot(tmp_path, monkeypatch, robot, site, named):
    # final review I3: the module's replay dataset was recorded in one world (site) with one robot's sensors; replayed
    # on another site the module localizes those scans against the wrong map -- the loc.* checks are SKIP, with why
    from navrec import Record, write_records
    ds = tmp_path / "datasets"
    ds.mkdir()
    write_records(str(ds / "garage_tour.navrec"), {"ports": {"scan": "scan.sensor/v1"}, "robot": robot, "site": site},
                  [Record(1.0, "scan", b"\0" * 44)])
    monkeypatch.setenv("NAV_DATASETS", str(ds))
    res = loc_suite.run_loc(_layout(tmp_path), "twod_noisy", SITE, str(tmp_path / "w"))
    assert [r.id for r in res] == list(IDS) and {r.result for r in res} == {"SKIP"}, [(r.id, r.result) for r in res]
    assert named in res[0].evidence and "garage_tour.navrec" in res[0].evidence, res[0].evidence


def test_l1loc_missing_dataset_is_an_env_error(tmp_path, monkeypatch):
    monkeypatch.setenv("NAV_DATASETS", str(tmp_path / "nothing"))
    with pytest.raises(EnvError) as e:
        loc_suite.run_loc(_layout(tmp_path), "twod_noisy", SITE, str(tmp_path / "w"))
    assert "is not there" in str(e.value) and "make_dataset.py" in str(e.value), str(e.value)


def test_l1loc_without_replay_gives_no_results(tmp_path):
    from profile_lib.layout import Layout
    assert loc_suite.run_loc(Layout(REPO), "tracer_mini", SITE, str(tmp_path / "w")) == []


def test_l1loc_dataset_without_a_port_the_module_needs(tmp_path, monkeypatch):    # final review fix 4 (Focus 3)
    import shutil
    import yaml
    from navrec import Record, write_records
    pkg = tmp_path / "pkg"
    shutil.copytree(FIX, pkg)
    mod = pkg / "modules" / "_catalog" / "test_loc_noisy.yaml"
    doc = yaml.safe_load(mod.read_text())
    doc["nodes"][0]["inputs"]["odom"] = {"port": "chassis.odom", "accepts": ["odom.wheel/v2"]}     # required
    mod.write_text(yaml.safe_dump(doc, sort_keys=False))
    ds = tmp_path / "datasets"
    ds.mkdir()
    write_records(str(ds / "garage_tour.navrec"), {"ports": {"scan": "scan.sensor/v1"}}, [Record(1.0, "scan", b"\0" * 44)])
    monkeypatch.setenv("NAV_DATASETS", str(ds))
    from profile_lib.layout import Layout
    with pytest.raises(EnvError) as e:
        loc_suite.run_loc(Layout(REPO, [str(pkg)], str(tmp_path / "ws")), "twod_noisy", SITE, str(tmp_path / "w"))
    msg = str(e.value)
    assert "garage_tour.navrec" in msg and "odom" in msg and "loc.odom" in msg and "chassis.odom" in msg, msg


# --- final review fix 3: wait for the replay's done (bounded), and every scan must have reached the module ---

def _rec_file(path, done):
    from navrec import Record, write_records
    recs = [Record(1.0, "scan", b"x")] + ([Record(2.0, "done", b"")] if done else [])
    write_records(str(path), {"ports": {}}, recs)


def test_wait_for_done_polls_until_the_replay_says_done(tmp_path):
    path = tmp_path / "rec.navrec"
    _rec_file(path, done=False)
    clock = {"t": 0.0}

    def sleep(s):
        clock["t"] += s
        if clock["t"] >= 2.0:
            _rec_file(path, done=True)
    assert loc_suite.wait_for_done(str(path), 10.0, clock=lambda: clock["t"], sleep=sleep) is True
    assert 2.0 <= clock["t"] < 3.0


def test_wait_for_done_gives_up_at_the_deadline(tmp_path):
    path = tmp_path / "rec.navrec"
    _rec_file(path, done=False)
    clock = {"t": 0.0}

    def sleep(s):
        clock["t"] += s
    assert loc_suite.wait_for_done(str(path), 10.0, clock=lambda: clock["t"], sleep=sleep) is False
    assert clock["t"] >= 10.0


def test_a_short_replay_is_an_env_error():
    loc_suite.check_replayed(100, 100, "d.navrec")
    loc_suite.check_replayed(100, 97, "d.navrec")              # a rare dropped message is tolerated
    with pytest.raises(EnvError) as e:
        loc_suite.check_replayed(100, 50, "d.navrec")
    assert "50 of 100 scans" in str(e.value) and "d.navrec" in str(e.value)


def test_the_recorder_records_the_replay_s_done(tmp_path):
    from profile_lib.assemble import plan
    from render import load_profiles
    layout = _layout(tmp_path)
    robot, site = load_profiles(layout, "twod_noisy", SITE)
    loc = dict(plan(robot, layout, "nav").chosen)["localization"]
    flow = loc_suite.l1loc_dataflow(layout, robot, site, loc, "/d.navrec", {"scan": "scan.sensor/v1"},
                                    [{"t": 1.0, "pose": [0, 0, 0]}], str(tmp_path), REPO, str(tmp_path / "gen"))
    rec = {n["id"]: n for n in flow["nodes"]}["l1loc_rec"]
    assert rec["inputs"]["done"] == "replay/done"


def test_l1loc_fills_the_module_s_placeholders_like_l2(tmp_path):     # P3: carto2d's @FLOW_MODE@, @MAP_<TYPE>@
    from profile_lib.assemble import plan
    from render import load_profiles
    layout = _layout(tmp_path)
    robot, site = load_profiles(layout, "twod_noisy", SITE)
    loc = dict(plan(robot, layout, "nav").chosen)["localization"]
    flow = loc_suite.l1loc_dataflow(layout, robot, site, loc, "/d.navrec", {"scan": "scan.sensor/v1"},
                                    [{"t": 1.0, "pose": [0, 0, 0]}], str(tmp_path), REPO, str(tmp_path / "gen"))
    env = {n["id"]: n for n in flow["nodes"]}["loc"]["env"]
    assert env["LOC_FLOW"] == "nav" and env["LOC_ROBOT"] == robot["robot_id"], env
