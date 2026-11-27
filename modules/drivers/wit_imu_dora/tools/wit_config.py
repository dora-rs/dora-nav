#!/usr/bin/env python3
"""wit_config.py -- read or set a WitMotion HWT9073-485's output rate and baud rate over Modbus RTU (Hunter SE plan 1).

  wit_config.py read --port /dev/serial/by-id/... [--baud 9600] [--slave 0x50]
  wit_config.py set  --port /dev/serial/by-id/... --rate 200 --baud-new 115200 [--baud 9600] [--slave 0x50]

`set` writes the sensor's settings (unlock 0x69 = 0xB588, RRATE 0x03, BAUD 0x04, then SAVE 0x00 = 0x0000) and is run
only after the user's go. Register numbers and codes are the WIT standard ones; check them against the HWT9073 manual
(see this module's README). --baud is the rate the sensor speaks now (factory default 9600). Standard library only.
"""
import argparse
import os
import select
import sys
import termios
import time
import tty

BAUD_CODES = {4800: 0x01, 9600: 0x02, 19200: 0x03, 38400: 0x04, 57600: 0x05, 115200: 0x06, 230400: 0x07}
RATE_CODES = {0.2: 0x01, 0.5: 0x02, 1: 0x03, 2: 0x04, 5: 0x05, 10: 0x06, 20: 0x07, 50: 0x08, 100: 0x09, 200: 0x0B}
REG_SAVE, REG_RRATE, REG_BAUD, REG_UNLOCK = 0x00, 0x03, 0x04, 0x69
UNLOCK_KEY = 0xB588


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def _with_crc(body):
    c = crc16(body)
    return bytes(body) + bytes([c & 0xFF, c >> 8])


def read_frame(slave, start, count):
    return _with_crc([slave, 0x03, start >> 8, start & 0xFF, count >> 8, count & 0xFF])


def write_frame(slave, reg, value):
    return _with_crc([slave, 0x06, reg >> 8, reg & 0xFF, value >> 8, value & 0xFF])


def baud_code(baud):
    if baud not in BAUD_CODES:
        raise ValueError("unsupported baud rate %r (one of %s)" % (baud, sorted(BAUD_CODES)))
    return BAUD_CODES[baud]


def rate_code(rate):
    if rate not in RATE_CODES:
        raise ValueError("unsupported output rate %r Hz (one of %s)" % (rate, sorted(RATE_CODES)))
    return RATE_CODES[rate]


def set_frames(slave, baud, rate):
    """Unlock, output rate, baud rate, save: the frames `set` sends, in order."""
    return [write_frame(slave, REG_UNLOCK, UNLOCK_KEY), write_frame(slave, REG_RRATE, rate_code(rate)),
            write_frame(slave, REG_BAUD, baud_code(baud)), write_frame(slave, REG_SAVE, 0x0000)]


def parse_read_response(frame, slave, count):
    n = 5 + 2 * count
    if len(frame) < n or frame[0] != slave or frame[1] != 0x03 or frame[2] != 2 * count:
        raise ValueError("not a read response of %d registers from slave 0x%02x: %s" % (count, slave, frame.hex()))
    c = crc16(frame[:3 + 2 * count])
    if frame[3 + 2 * count] != (c & 0xFF) or frame[4 + 2 * count] != c >> 8:
        raise ValueError("bad CRC: %s" % frame.hex())
    return [frame[3 + 2 * i] << 8 | frame[4 + 2 * i] for i in range(count)]


# --- serial I/O (termios) ---

def _open(port, baud):
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY)
    tty.setraw(fd)
    attrs = termios.tcgetattr(fd)
    speed = getattr(termios, "B%d" % baud)
    attrs[4] = attrs[5] = speed
    attrs[2] |= termios.CLOCAL | termios.CREAD
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIFLUSH)
    return fd


def _transact(fd, frame, want, timeout_s=0.2):
    termios.tcflush(fd, termios.TCIFLUSH)
    os.write(fd, frame)
    out, deadline = b"", time.monotonic() + timeout_s
    while len(out) < want and time.monotonic() < deadline:
        r, _, _ = select.select([fd], [], [], max(0.0, deadline - time.monotonic()))
        if r:
            out += os.read(fd, want - len(out))
    return out


def cmd_read(a):
    fd = _open(a.port, a.baud)
    try:
        regs = parse_read_response(_transact(fd, read_frame(a.slave, REG_RRATE, 2), 9), a.slave, 2)
    finally:
        os.close(fd)
    rates = {v: k for k, v in RATE_CODES.items()}
    bauds = {v: k for k, v in BAUD_CODES.items()}
    print("RRATE 0x%02x (%s Hz), BAUD 0x%02x (%s)" % (regs[0], rates.get(regs[0], "?"), regs[1], bauds.get(regs[1], "?")))
    return 0


def cmd_set(a):
    fd = _open(a.port, a.baud)
    try:
        for f in set_frames(a.slave, a.baud_new, a.rate):
            echo = _transact(fd, f, 8)
            if echo != f:            # function 0x06 echoes the request
                print("no echo for %s (got %s)" % (f.hex(), echo.hex()), file=sys.stderr)
                return 1
            time.sleep(0.05)
    finally:
        os.close(fd)
    print("set: rate %s Hz, baud %d (saved); the sensor now speaks %d baud" % (a.rate, a.baud_new, a.baud_new))
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("read", "set"):
        p = sub.add_parser(name)
        p.add_argument("--port", required=True)
        p.add_argument("--baud", type=int, default=9600, help="the rate the sensor speaks now")
        p.add_argument("--slave", type=lambda s: int(s, 0), default=0x50)
        if name == "set":
            p.add_argument("--rate", type=float, required=True)
            p.add_argument("--baud-new", type=int, required=True)
    a = ap.parse_args(argv)
    if a.cmd == "set":
        a.rate = int(a.rate) if a.rate == int(a.rate) else a.rate
        rate_code(a.rate), baud_code(a.baud_new)       # refuse before touching the port
        return cmd_set(a)
    return cmd_read(a)


if __name__ == "__main__":
    sys.exit(main())
