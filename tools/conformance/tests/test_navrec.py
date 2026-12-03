"""navrec v1: file format, truncation, mono-stamp shifting, replay schedule. Pure functions, no dora."""
import json
import os
import struct

import pytest

from navrec import MAGIC, Record, Writer, port_entries, read_records, replay_schedule, shift_stamp, write_records
from profile_lib.types import load_types

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))


def test_roundtrip(tmp_path):
    p = str(tmp_path / "a.navrec")
    write_records(p, {"ports": {"scan": "scan.sensor/v1"}},
                  [Record(10.0, "scan", b"\x00" * 44), Record(10.1, "odom", b"{}")])
    with open(p, "rb") as f:
        assert f.read(8) == MAGIC
    meta, recs = read_records(p)
    assert meta["ports"] == {"scan": "scan.sensor/v1"} and [r.name for r in recs] == ["scan", "odom"]
    assert recs[0] == Record(10.0, "scan", b"\x00" * 44) and recs[1].data == b"{}"
    assert "truncated" not in meta


def test_writer_appends_and_flushes(tmp_path):
    p = str(tmp_path / "w.navrec")
    w = Writer(p, {"ports": {"x": None}})
    w.add(1.0, "x", b"abc")
    w.close()
    meta, recs = read_records(p)
    assert meta["ports"] == {"x": None} and recs == [Record(1.0, "x", b"abc")]
    assert "created_mono" in meta and "host" in meta


@pytest.mark.parametrize("cut", [1, 5, 14, 20])
def test_truncated_tail_is_dropped(tmp_path, cut):
    p = str(tmp_path / "t.navrec")
    write_records(p, {"ports": {}}, [Record(1.0, "a", b"12345"), Record(2.0, "b", b"67890")])
    raw = open(p, "rb").read()
    open(p, "wb").write(raw[:-cut])
    meta, recs = read_records(p)
    assert meta["truncated"] is True
    assert [r.name for r in recs] == ["a"] and recs[0].data == b"12345"


def test_bad_magic(tmp_path):
    p = str(tmp_path / "b.navrec")
    open(p, "wb").write(b"NOPE\n" + b"\0" * 30)
    with pytest.raises(ValueError):
        read_records(p)


def test_replay_shifts_mono_stamps_only():
    types = load_types([REPO])
    scan = struct.pack("<dd", 100.0, 0.1) + b"\x00" * 28
    out = shift_stamp(scan, types["scan.sensor/v1"], 5.0)
    assert struct.unpack_from("<d", out)[0] == 105.0 and out[8:] == scan[8:]
    odom = json.dumps({"header": {"timestamp": 1.0, "stamp_mono": 100.0}}).encode()
    out = json.loads(shift_stamp(odom, types["odom.wheel/v2"], 5.0))
    assert out["header"] == {"timestamp": 1.0, "stamp_mono": 105.0}
    assert shift_stamp(odom, types["odom.wheel/v1"], 5.0) == odom
    assert shift_stamp(odom, None, 5.0) == odom


def test_shift_stamp_tolerates_missing_field_and_short_data():
    types = load_types([REPO])
    odom = json.dumps({"header": {"timestamp": 1.0}}).encode()
    assert shift_stamp(odom, types["odom.wheel/v2"], 5.0) == odom
    assert shift_stamp(b"not json", types["odom.wheel/v2"], 5.0) == b"not json"
    assert shift_stamp(b"\x00\x01", types["scan.sensor/v1"], 5.0) == b"\x00\x01"


def test_schedule_keeps_relative_timing():
    recs = [Record(10.0, "a", b""), Record(10.25, "b", b""), Record(11.0, "a", b"")]
    sched = replay_schedule(recs, 100.0)
    assert [round(t, 6) for t, _ in sched] == [100.0, 100.25, 101.0]
    assert [r for _, r in sched] == recs
    assert replay_schedule([], 5.0) == []


def test_port_entries_unknown_type_is_an_error_null_is_no_shift():
    types = load_types([REPO])
    got = port_entries({"scan": "scan.sensor/v1", "raw": None, "blank": ""}, types)
    assert got == {"scan": types["scan.sensor/v1"], "raw": None, "blank": None}
    with pytest.raises(ValueError) as e:
        port_entries({"scan": "scan.sensor/V1"}, types)
    assert "scan" in str(e.value) and "scan.sensor/V1" in str(e.value)


def test_flush_if_due_flushes_without_a_new_record(tmp_path, monkeypatch):    # P2 final review: L1-loc polls the file
    import navrec
    clock = {"t": 100.0}
    monkeypatch.setattr(navrec.time, "monotonic", lambda: clock["t"])
    path = str(tmp_path / "f.navrec")
    w = navrec.Writer(path, {"ports": {}})
    w.add(100.1, "done", b"")                           # within the second: still buffered
    assert [r.name for r in navrec.read_records(path)[1]] == []
    clock["t"] = 101.5
    w.flush_if_due()                                   # no new record, but a second has passed
    assert [r.name for r in navrec.read_records(path)[1]] == ["done"]
    w.close()
