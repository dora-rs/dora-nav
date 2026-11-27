"""wit_config.py frame building (Hunter SE plan 1, Task 1.4). Run: python3 -m pytest -q modules/drivers/wit_imu_dora/tools"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import wit_config as wc  # noqa: E402


def test_crc_matches_cpp_vector():          # the same vector as test_modbus_rtu.cpp Crc16KnownVector
    assert wc.crc16(bytes([0x01, 0x03, 0x00, 0x00, 0x00, 0x0A])) == 0xCDC5


def test_write_frame():                     # function 0x06, register and value big-endian, CRC low byte first
    f = wc.write_frame(0x50, 0x69, 0xB588)
    assert f[:6] == bytes([0x50, 0x06, 0x00, 0x69, 0xB5, 0x88])
    crc = wc.crc16(f[:6])
    assert f[6:] == bytes([crc & 0xFF, crc >> 8])


def test_read_frame():
    f = wc.read_frame(0x50, 0x34, 6)
    assert f[:6] == bytes([0x50, 0x03, 0x00, 0x34, 0x00, 0x06]) and len(f) == 8


def test_codes():                           # WIT standard codes (check against the HWT9073 manual)
    assert wc.baud_code(9600) == 0x02 and wc.baud_code(115200) == 0x06
    assert wc.rate_code(100) == 0x09 and wc.rate_code(200) == 0x0B
    with pytest.raises(ValueError):
        wc.baud_code(12345)
    with pytest.raises(ValueError):
        wc.rate_code(150)


def test_set_frames_order():                # unlock, output rate, baud rate, save
    frames = wc.set_frames(0x50, baud=115200, rate=200)
    assert [f[2:4] for f in frames] == [bytes([0x00, 0x69]), bytes([0x00, 0x03]), bytes([0x00, 0x04]),
                                        bytes([0x00, 0x00])]
    assert frames[0][4:6] == bytes([0xB5, 0x88]) and frames[1][4:6] == bytes([0x00, 0x0B])
    assert frames[2][4:6] == bytes([0x00, 0x06]) and frames[3][4:6] == bytes([0x00, 0x00])


def test_parse_read_response():
    body = bytes([0x50, 0x03, 4, 0x00, 0x0B, 0x00, 0x06])
    crc = wc.crc16(body)
    assert wc.parse_read_response(body + bytes([crc & 0xFF, crc >> 8]), 0x50, 2) == [0x0B, 0x06]
    with pytest.raises(ValueError):
        wc.parse_read_response(body + bytes([0, 0]), 0x50, 2)
