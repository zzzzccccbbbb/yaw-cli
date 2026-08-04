"""CRC16 vectors aligned with firmware/lib/geist-zephyr/tests/src/test_crc.c."""

from yaw_cli.crc16 import crc16


def test_empty():
    assert crc16(b"") == 0xFFFF


def test_known_vector_123456789():
    assert crc16(b"123456789") == 0x29B1


def test_single_byte_zero():
    assert crc16(b"\x00") == 0xE1F0


def test_single_byte_ff():
    assert crc16(b"\xff") == 0xFF00
