"""make_dataset.py's failure path (final review I2): a tour that hit the world must not leave its recording where L1-loc
reads datasets. dora is stubbed here: the stub start writes what the recorder would, wait_tour reports collisions. The
successful path runs with dora in test_loc_suite_dora.py."""
import os
import sys

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
CONF = os.path.dirname(HERE)
sys.path.insert(0, CONF)
FIX = os.path.join(HERE, "fixtures", "loc_noisy_pkg")

import make_dataset  # noqa: E402


def test_a_tour_that_hit_the_world_keeps_the_old_dataset(tmp_path, monkeypatch, capsys):
    out = tmp_path / "datasets" / "garage_tour.navrec"
    out.parent.mkdir()
    out.write_bytes(b"the good one")
    written = []

    def start(yml, name, work):
        flow = yaml.safe_load(open(yml))
        rec = next(n for n in flow["nodes"] if n["id"] == "recorder")
        written.append(rec["env"]["NAVREC_OUT"])
        open(rec["env"]["NAVREC_OUT"], "wb").write(b"a recording of a tour that hit a wall")
        return "uuid"
    monkeypatch.setattr(make_dataset.dora_util, "start", start)
    monkeypatch.setattr(make_dataset.dora_util, "log_dir", lambda work, uuid: str(work))
    monkeypatch.setattr(make_dataset.dora_util, "stop", lambda name, grace_s=None: None)
    monkeypatch.setattr(make_dataset, "wait_tour", lambda log, seconds: (True, 2, 0.05))
    rc = make_dataset.main(["--robot", "twod_noisy", "--site", "garage_20261121", "--package", FIX,
                            "--workspace", str(tmp_path / "ws"), "--out", str(out), "--seconds", "20"])
    err = capsys.readouterr().err
    assert rc == 2 and "2 time(s)" in err, err
    assert written == [str(out) + ".partial"]                    # the recorder writes beside, not over the dataset
    assert out.read_bytes() == b"the good one"                   # the old dataset is untouched
    assert os.path.exists(written[0]) and written[0] in err, err  # the failed recording is kept, and named
