"""navrec v1: the recording file of the conformance tools (raw message bytes with a CLOCK_MONOTONIC receive time).

Pure functions, no dora. File: MAGIC, then records  struct.pack("<dII", t_mono, len(name), len(data)) + name + data.
The first record is "_meta", its data the JSON {"ports": {input: type or None}, "created_mono": t, "host": name}.
Replay (docs/SENSOR_CONTRACT.md): every port is shifted by one offset (now - the first record's t); only a type with
clock "mono" gets the stamp inside the message shifted by that offset too, so the data looks live."""
import json
import socket
import struct
import time
from collections import namedtuple

MAGIC = b"NAVREC1\n"
META = "_meta"
HEAD = struct.Struct("<dII")
FLUSH_EVERY_S = 1.0

Record = namedtuple("Record", "t name data")


def _pack(t, name, data):
    n = name.encode("utf-8")
    return HEAD.pack(t, len(n), len(data)) + n + bytes(data)


def _meta_full(meta):
    m = dict(meta)
    m.setdefault("created_mono", time.monotonic())
    m.setdefault("host", socket.gethostname())
    return m


def write_records(path, meta, records):
    w = Writer(path, meta)
    try:
        for r in records:
            w.add(r.t, r.name, r.data)
    finally:
        w.close()


class Writer:
    """Appends records one by one; flushes to the OS at most every second (and on close)."""

    def __init__(self, path, meta):
        self._f = open(path, "wb")
        self._f.write(MAGIC)
        self._f.write(_pack(0.0, META, json.dumps(_meta_full(meta)).encode("utf-8")))
        self._f.flush()
        self._last = time.monotonic()

    def add(self, t, name, data):
        self._f.write(_pack(t, name, data))
        self.flush_if_due()

    def flush_if_due(self):
        """Flush when a second has passed since the last flush, with or without a new record (a reader polling the
        file sees the last records even when nothing else arrives)."""
        now = time.monotonic()
        if now - self._last >= FLUSH_EVERY_S:
            self._f.flush()
            self._last = now

    def close(self):
        if not self._f.closed:
            self._f.flush()
            self._f.close()


def read_records(path):
    """(meta, [Record]). A file cut short loses its last, partial record and gets meta["truncated"] = True."""
    with open(path, "rb") as f:
        buf = f.read()
    if buf[:len(MAGIC)] != MAGIC:
        raise ValueError("%s: not a navrec v1 file (bad magic)" % path)
    pos, out, truncated = len(MAGIC), [], False
    while pos < len(buf):
        if pos + HEAD.size > len(buf):
            truncated = True
            break
        t, ln, ld = HEAD.unpack_from(buf, pos)
        end = pos + HEAD.size + ln + ld
        if end > len(buf):
            truncated = True
            break
        name = buf[pos + HEAD.size:pos + HEAD.size + ln].decode("utf-8", "replace")
        out.append(Record(t, name, buf[pos + HEAD.size + ln:end]))
        pos = end
    if not out or out[0].name != META:
        raise ValueError("%s: no _meta record" % path)
    meta = json.loads(out[0].data.decode("utf-8"))
    if truncated:
        meta["truncated"] = True
    return meta, out[1:]


def port_entries(ports, registry):
    """{port: registry entry or None} for {port: type name or None}. A port with no type (None / "") is not shifted;
    a type name the registry does not know is an error (a misspelling must not mean "do not shift"): ValueError naming
    the port and the type."""
    out = {}
    for port, t in ports.items():
        if not t:
            out[port] = None
        elif t not in registry:
            raise ValueError("port %s: unknown type %r (not in the type registry)" % (port, t))
        else:
            out[port] = registry[t]
    return out


def shift_stamp(data, type_entry, offset):
    """data with the in-message stamp moved by offset; only for clock == "mono" types. Binary: the f64 at
    stamp.binary_f64_at; JSON: the number at the dotted path stamp.json (field missing or data malformed: unchanged)."""
    if not type_entry or type_entry.get("clock") != "mono":
        return data
    stamp = type_entry.get("stamp") or {}
    if "binary_f64_at" in stamp:
        at = int(stamp["binary_f64_at"])
        if len(data) < at + 8:
            return data
        v = struct.unpack_from("<d", data, at)[0]
        return data[:at] + struct.pack("<d", v + offset) + data[at + 8:]
    if "json" in stamp:
        try:
            obj = json.loads(data)
        except ValueError:
            return data
        keys = stamp["json"].split(".")
        d = obj
        for k in keys[:-1]:
            if not isinstance(d, dict) or k not in d:
                return data
            d = d[k]
        v = d.get(keys[-1]) if isinstance(d, dict) else None
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            return data
        d[keys[-1]] = v + offset
        return json.dumps(obj).encode("utf-8")
    return data


def replay_schedule(records, t_now):
    """[(send time, record)]: offset = t_now - the first record's t, the relative timing kept."""
    if not records:
        return []
    off = t_now - records[0].t
    return [(r.t + off, r) for r in records]
