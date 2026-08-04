"""Consistent-overhead byte stuffing — matches geist_cobs_encode/decode."""

from __future__ import annotations


def cobs_encode(src: bytes) -> bytes:
    """Encode without trailing 0x00 delimiter (caller appends it)."""
    if not src:
        return bytes([0x01])

    out = bytearray([0])  # placeholder for first code
    code_idx = 0
    code = 1

    for b in src:
        if b == 0:
            out[code_idx] = code
            code = 1
            code_idx = len(out)
            out.append(0)
        else:
            out.append(b)
            code += 1
            if code == 0xFF:
                out[code_idx] = code
                code = 1
                code_idx = len(out)
                out.append(0)

    out[code_idx] = code
    return bytes(out)


def cobs_decode(src: bytes) -> bytes:
    """Decode COBS frame body (no trailing delimiter). Raises ValueError."""
    if not src:
        return b""

    out = bytearray()
    i = 0
    n = len(src)
    while i < n:
        code = src[i]
        if code == 0:
            raise ValueError("unexpected 0x00 in COBS stream")
        i += 1
        for _ in range(1, code):
            if i >= n:
                raise ValueError("truncated COBS block")
            out.append(src[i])
            i += 1
        if code < 0xFF and i < n:
            out.append(0)
    return bytes(out)
