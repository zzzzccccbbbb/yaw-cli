"""Serial link: pyserial + frame accumulator."""

from __future__ import annotations

import time
from typing import Iterator, Optional

import serial

from yaw_cli import motor_pb2
from yaw_cli.frame import (
    MSGTYPE_SETPOINT,
    MSGTYPE_TELEMETRY,
    decode_frame,
    encode_frame,
)

DEFAULT_BAUD = 115200


class YawLink:
    def __init__(self, port: str, baud: int = DEFAULT_BAUD, timeout: float = 0.05):
        if not (port.startswith("/dev/") or port.upper().startswith("COM")):
            raise ValueError(
                f"pass an explicit serial path, e.g. /dev/ttyUSB0 or COM7 "
                f"(got {port!r})"
            )
        self._ser = serial.Serial(
            port=port,
            baudrate=baud,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
        )
        self._rx_buf = bytearray()
        self._seq = 0  # last issued setpoint seq; next is _seq+1 starting at 1
        self.stats = {
            "rx_ok": 0,
            "rx_crc_err": 0,
            "rx_decode_err": 0,
            "tx": 0,
        }

    def close(self) -> None:
        self._ser.close()

    def __enter__(self) -> "YawLink":
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    def next_seq(self) -> int:
        self._seq = (self._seq + 1) & 0xFFFFFFFF
        if self._seq == 0:
            self._seq = 1
        return self._seq

    def send_setpoint(
        self,
        angle_rad: float,
        mode: int = motor_pb2.YAW_MODE_LOCKED,
        seq: Optional[int] = None,
        timestamp_us: Optional[int] = None,
    ) -> int:
        if mode == motor_pb2.YAW_MODE_UNSPECIFIED:
            raise ValueError("mode must not be UNSPECIFIED")
        if seq is None:
            seq = self.next_seq()
        if timestamp_us is None:
            timestamp_us = time.monotonic_ns() // 1000
        sp = motor_pb2.YawSetpoint(
            angle_rad=angle_rad,
            mode=mode,
            seq=seq & 0xFFFFFFFF,
            timestamp_us=timestamp_us & 0xFFFFFFFFFFFFFFFF,
        )
        wire = encode_frame(MSGTYPE_SETPOINT, sp.SerializeToString())
        self._ser.write(wire)
        self.stats["tx"] += 1
        return seq

    def _feed(self, data: bytes) -> list[tuple[int, bytes]]:
        out: list[tuple[int, bytes]] = []
        self._rx_buf.extend(data)
        while True:
            try:
                i = self._rx_buf.index(0x00)
            except ValueError:
                break
            frame = bytes(self._rx_buf[:i])
            del self._rx_buf[: i + 1]
            if not frame:
                continue
            try:
                out.append(decode_frame(frame))
                self.stats["rx_ok"] += 1
            except ValueError as e:
                msg = str(e)
                if "CRC" in msg:
                    self.stats["rx_crc_err"] += 1
                else:
                    self.stats["rx_decode_err"] += 1
        return out

    def poll(self) -> list[tuple[int, bytes]]:
        n = self._ser.in_waiting
        data = self._ser.read(n if n else 1)
        if not data:
            return []
        return self._feed(data)

    def read_telemetry(self, wait_s: float = 0.5) -> Optional[motor_pb2.YawTelemetry]:
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            for msg_type, payload in self.poll():
                if msg_type != MSGTYPE_TELEMETRY:
                    continue
                t = motor_pb2.YawTelemetry()
                t.ParseFromString(payload)
                return t
            time.sleep(0.001)
        return None

    def iter_telemetry(self) -> Iterator[motor_pb2.YawTelemetry]:
        while True:
            for msg_type, payload in self.poll():
                if msg_type != MSGTYPE_TELEMETRY:
                    continue
                t = motor_pb2.YawTelemetry()
                t.ParseFromString(payload)
                yield t
            time.sleep(0.001)
