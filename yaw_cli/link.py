"""Serial link: pyserial + frame accumulator."""

from __future__ import annotations

import time
from typing import Iterator, Optional

import serial

from yaw_cli import motor_pb2
from yaw_cli.frame import (
    MSGTYPE_PITCH_SETPOINT,
    MSGTYPE_PITCH_TELEMETRY,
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

    def send_pitch_setpoint(
        self,
        angle_rad: float,
        mode: int = motor_pb2.PITCH_MODE_LOCKED,
        seq: Optional[int] = None,
        timestamp_us: Optional[int] = None,
    ) -> int:
        """#33: PitchSetpoint on msg_type 0x22 (requires CONFIG_PITCH_AXIS=y)."""
        if mode == motor_pb2.PITCH_MODE_UNSPECIFIED:
            raise ValueError("mode must not be UNSPECIFIED")
        if seq is None:
            seq = self.next_seq()
        if timestamp_us is None:
            timestamp_us = time.monotonic_ns() // 1000
        sp = motor_pb2.PitchSetpoint(
            angle_rad=angle_rad,
            mode=mode,
            seq=seq & 0xFFFFFFFF,
            timestamp_us=timestamp_us & 0xFFFFFFFFFFFFFFFF,
        )
        wire = encode_frame(MSGTYPE_PITCH_SETPOINT, sp.SerializeToString())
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

    def drain_rx(self) -> None:
        """Drop OS + decoder backlog so the next read is post-command."""
        n = self._ser.in_waiting
        if n:
            self._ser.read(n)
        self._rx_buf.clear()

    def _parse_telem(self, payload: bytes) -> motor_pb2.YawTelemetry:
        t = motor_pb2.YawTelemetry()
        t.ParseFromString(payload)
        return t

    def read_telemetry(
        self, wait_s: float = 0.5, *, fresh: bool = False
    ) -> Optional[motor_pb2.YawTelemetry]:
        """Return the next telemetry frame. fresh=True drains backlog first."""
        if fresh:
            self.drain_rx()
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            for msg_type, payload in self.poll():
                if msg_type != MSGTYPE_TELEMETRY:
                    continue
                return self._parse_telem(payload)
            time.sleep(0.001)
        return None

    def collect_latest(
        self, duration_s: float = 1.0, *, fresh: bool = True
    ) -> Optional[motor_pb2.YawTelemetry]:
        """Collect frames for duration_s; return the last one (post-settle)."""
        if fresh:
            self.drain_rx()
        deadline = time.monotonic() + duration_s
        last: Optional[motor_pb2.YawTelemetry] = None
        while time.monotonic() < deadline:
            for msg_type, payload in self.poll():
                if msg_type != MSGTYPE_TELEMETRY:
                    continue
                last = self._parse_telem(payload)
            time.sleep(0.001)
        return last

    def wait_telemetry(
        self,
        pred,
        wait_s: float = 0.5,
        *,
        fresh: bool = True,
    ) -> Optional[motor_pb2.YawTelemetry]:
        """Drain (optional), then return the first frame matching pred(t)."""
        if fresh:
            self.drain_rx()
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            for msg_type, payload in self.poll():
                if msg_type != MSGTYPE_TELEMETRY:
                    continue
                t = self._parse_telem(payload)
                if pred(t):
                    return t
            time.sleep(0.001)
        return None

    def wait_settled(
        self,
        target_rad: float,
        wait_s: float = 8.0,
        angle_tol_rad: float = 0.06,
        hold_n: int = 8,
        min_wait_s: float = 1.0,
        *,
        fresh: bool = False,
    ) -> tuple[Optional[motor_pb2.YawTelemetry], bool]:
        """Wait until |angle-target| stays within tol for hold_n frames.

        Returns (frame, settled). On timeout returns the frame with the
        smallest |err| seen (not merely the last), so a mid-climb glitch at
        the end of the window cannot hide a better sample. Voltage-mode ki
        after clear→setpoint often needs several seconds.
        """
        if fresh:
            self.drain_rx()
        t0 = time.monotonic()
        deadline = t0 + wait_s
        best: Optional[motor_pb2.YawTelemetry] = None
        best_err = float("inf")
        streak = 0
        while time.monotonic() < deadline:
            for msg_type, payload in self.poll():
                if msg_type != MSGTYPE_TELEMETRY:
                    continue
                t = self._parse_telem(payload)
                err = abs(t.angle_rad - target_rad)
                if err < best_err:
                    best_err = err
                    best = t
                elapsed = time.monotonic() - t0
                if elapsed < min_wait_s:
                    streak = 0
                    continue
                if err <= angle_tol_rad:
                    streak += 1
                    if streak >= hold_n:
                        return t, True
                else:
                    streak = 0
            time.sleep(0.001)
        return best, False

    def iter_telemetry(self) -> Iterator[motor_pb2.YawTelemetry]:
        while True:
            for msg_type, payload in self.poll():
                if msg_type != MSGTYPE_TELEMETRY:
                    continue
                yield self._parse_telem(payload)
            time.sleep(0.001)

    def _parse_pitch_telem(self, payload: bytes) -> motor_pb2.PitchTelemetry:
        t = motor_pb2.PitchTelemetry()
        t.ParseFromString(payload)
        return t

    def read_pitch_telemetry(
        self, wait_s: float = 0.5, *, fresh: bool = False
    ) -> Optional[motor_pb2.PitchTelemetry]:
        if fresh:
            self.drain_rx()
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            for msg_type, payload in self.poll():
                if msg_type != MSGTYPE_PITCH_TELEMETRY:
                    continue
                return self._parse_pitch_telem(payload)
            time.sleep(0.001)
        return None

    def wait_pitch_telemetry(
        self,
        pred,
        wait_s: float = 0.5,
        *,
        fresh: bool = True,
    ) -> Optional[motor_pb2.PitchTelemetry]:
        if fresh:
            self.drain_rx()
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            for msg_type, payload in self.poll():
                if msg_type != MSGTYPE_PITCH_TELEMETRY:
                    continue
                t = self._parse_pitch_telem(payload)
                if pred(t):
                    return t
            time.sleep(0.001)
        return None

    def iter_pitch_telemetry(self) -> Iterator[motor_pb2.PitchTelemetry]:
        while True:
            for msg_type, payload in self.poll():
                if msg_type != MSGTYPE_PITCH_TELEMETRY:
                    continue
                yield self._parse_pitch_telem(payload)
            time.sleep(0.001)
