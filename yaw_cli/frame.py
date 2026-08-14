"""Wire framing: inner = [msg_type][pb][crc16_be]; wire = COBS(inner)||0x00."""

from __future__ import annotations

from yaw_cli.cobs import cobs_decode, cobs_encode
from yaw_cli.crc16 import crc16

# Must match firmware/foc-app/src/yaw_link.c
MSGTYPE_SETPOINT = 0x20
MSGTYPE_TELEMETRY = 0x21
MSGTYPE_PITCH_SETPOINT = 0x22
MSGTYPE_PITCH_TELEMETRY = 0x23


def encode_frame(msg_type: int, payload: bytes) -> bytes:
    inner = bytes([msg_type]) + payload
    c = crc16(inner)
    inner = inner + bytes([(c >> 8) & 0xFF, c & 0xFF])
    return cobs_encode(inner) + b"\x00"


def decode_frame(frame: bytes) -> tuple[int, bytes]:
    """Decode one frame body (delimiter already stripped)."""
    if not frame:
        raise ValueError("empty frame")
    if 0x00 in frame:
        raise ValueError("delimiter inside COBS body")
    inner = cobs_decode(frame)
    if len(inner) < 3:
        raise ValueError(f"inner too short ({len(inner)})")
    body, crc_hi, crc_lo = inner[:-2], inner[-2], inner[-1]
    got = (crc_hi << 8) | crc_lo
    expect = crc16(body)
    if got != expect:
        raise ValueError(f"CRC mismatch: 0x{got:04x} != 0x{expect:04x}")
    return body[0], body[1:]
