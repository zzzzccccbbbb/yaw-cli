"""COBS vectors aligned with firmware/lib/geist-zephyr/tests/src/test_cobs.c."""

from yaw_cli.cobs import cobs_decode, cobs_encode


def _roundtrip(data: bytes) -> None:
    enc = cobs_encode(data)
    assert 0x00 not in enc
    assert cobs_decode(enc) == data


def test_empty():
    _roundtrip(b"")


def test_single_zero():
    _roundtrip(b"\x00")


def test_single_nonzero():
    _roundtrip(b"\x42")


def test_no_zeros():
    _roundtrip(bytes([1, 2, 3, 4, 5]))


def test_all_zeros():
    _roundtrip(b"\x00\x00\x00\x00")


def test_mixed():
    _roundtrip(b"\x00\x01\x00\x02\x03\x00")


def test_wikipedia_vectors():
    # From Wikipedia / geist test_known_vector_wikipedia
    assert cobs_encode(b"\x00") == bytes([0x01, 0x01])
    assert cobs_encode(bytes([0x11, 0x22, 0x00, 0x33])) == bytes(
        [0x03, 0x11, 0x22, 0x02, 0x33]
    )
