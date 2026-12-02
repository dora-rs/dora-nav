"""recorder and replay as real dora nodes: source -> recorder (file 1), replay(file 1) -> recorder (file 2).
Only dataflows named conf-navrec-<pid> are started or stopped."""
import json
import os
import time

import pytest
import yaml

from conflib import dora_util
from navrec import read_records

HERE = os.path.dirname(os.path.abspath(__file__))
CONF = os.path.dirname(HERE)
NODES = os.path.join(CONF, "nodes")
SOURCE = os.path.join(HERE, "fixtures", "navrec_source.py")


def _flow(nodes):
    return {"nodes": nodes}


def _run(tmp_path, tag, nodes, timeout=25):
    yml = str(tmp_path / (tag + ".yml"))
    with open(yml, "w") as f:
        yaml.safe_dump(_flow(nodes), f)
    name = "conf-navrec-%d-%s" % (os.getpid(), tag)
    uuid = dora_util.start(yml, name, str(tmp_path))
    try:
        end = time.monotonic() + timeout          # both flows end by themselves: the source / replay ends, the
        while name in dora_util.running() and time.monotonic() < end:     # recorder sees its input close
            time.sleep(0.2)
    finally:
        dora_util.stop(name, grace_s=5)
    return uuid


def test_record_then_replay_reproduces_bytes_and_spacing(tmp_path):
    try:
        dora_util.running()
    except Exception as e:
        pytest.skip("no dora coordinator: %s" % e)
    f1, f2 = str(tmp_path / "one.navrec"), str(tmp_path / "two.navrec")
    types = json.dumps({"data": None})
    rec = lambda out: {"id": "recorder", "path": os.path.join(NODES, "recorder.py"),
                       "inputs": {"data": "%s/data" % ("src" if out == f1 else "replay")},
                       "env": {"NAVREC_OUT": out, "NAVREC_TYPES": types}}
    _run(tmp_path, "rec", [
        {"id": "src", "path": SOURCE, "inputs": {"tick": "dora/timer/millis/50"}, "outputs": ["data"]},
        rec(f1)])
    m1, r1 = read_records(f1)
    assert len(r1) == 20 and not m1.get("truncated")

    _run(tmp_path, "play", [
        {"id": "replay", "path": os.path.join(NODES, "replay.py"), "inputs": {"tick": "dora/timer/millis/5"},
         "outputs": ["data", "done"], "env": {"NAVREC_IN": f1, "NAVREC_DELAY_S": "1.5", "NAVREC_TYPES": types}},
        rec(f2)])
    m2, r2 = read_records(f2)
    assert [(r.name, r.data) for r in r1] == [(r.name, r.data) for r in r2]
    g1 = [b.t - a.t for a, b in zip(r1, r1[1:])]
    g2 = [b.t - a.t for a, b in zip(r2, r2[1:])]
    worst = max(abs(x - y) for x, y in zip(g1, g2))
    print("record gaps ms: mean %.1f; replay gaps mean %.1f; worst diff %.1f ms"
          % (1000 * sum(g1) / len(g1), 1000 * sum(g2) / len(g2), 1000 * worst))
    print([round(1000*x) for x in g1], [round(1000*x) for x in g2])
    assert worst < 0.020
