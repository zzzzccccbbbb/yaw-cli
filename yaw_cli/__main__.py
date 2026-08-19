"""yaw-cli entry: python -m yaw_cli …"""

from __future__ import annotations

import argparse
import math
import sys
import time

from yaw_cli import motor_pb2
from yaw_cli.link import DEFAULT_BAUD, YawLink

_MODE = {
    "passive": motor_pb2.YAW_MODE_PASSIVE,
    "locked": motor_pb2.YAW_MODE_LOCKED,
    "cooperative": motor_pb2.YAW_MODE_COOPERATIVE,
}

_PITCH_MODE = {
    "passive": motor_pb2.PITCH_MODE_PASSIVE,
    "locked": motor_pb2.PITCH_MODE_LOCKED,
    "cooperative": motor_pb2.PITCH_MODE_COOPERATIVE,
}


def _deg(rad: float) -> float:
    return rad * 180.0 / math.pi


def _add_port(p: argparse.ArgumentParser) -> None:
    p.add_argument(
        "--port",
        required=True,
        help="Serial device, e.g. /dev/ttyUSB0 (WSL) or COM7 (Windows). Required.",
    )
    p.add_argument("--baud", type=int, default=DEFAULT_BAUD)


def cmd_setpoint(args: argparse.Namespace) -> int:
    mode = _MODE[args.mode.lower()]
    angle = math.radians(args.angle_deg) if args.deg else args.angle
    with YawLink(args.port, args.baud) as link:
        link.drain_rx()
        seq = link.send_setpoint(angle, mode=mode)
        print(f"tx setpoint seq={seq} angle_rad={angle:.4f} mode={args.mode}")
        t, settled = link.wait_settled(
            angle,
            wait_s=args.settle_s,
            angle_tol_rad=math.radians(args.settle_tol_deg),
            hold_n=8,
            min_wait_s=1.0,
        )
        if t is None:
            print(f"no telemetry within {args.settle_s:.1f} s", file=sys.stderr)
            return 1
        err_deg = _deg(t.angle_rad - angle)
        print(
            f"telemetry seq={t.seq} angle={_deg(t.angle_rad):.2f}deg "
            f"err={err_deg:+.2f}deg vel={t.velocity:.3f} faults=0x{t.fault_flags:x} "
            f"settled={'yes' if settled else 'timeout'}"
        )
        if not settled:
            print(
                "WARN: settle timeout — angle never stayed within "
                f"±{args.settle_tol_deg:.1f}deg (showing best |err| frame)",
                file=sys.stderr,
            )
            return 1
    return 0


def cmd_stream(args: argparse.Namespace) -> int:
    n = 0
    with YawLink(args.port, args.baud) as link:
        try:
            for t in link.iter_telemetry():
                print(
                    f"seq={t.seq:6d}  angle={_deg(t.angle_rad):7.2f}deg  "
                    f"vel={t.velocity:7.3f}  iq={t.iq:6.3f}  "
                    f"faults=0x{t.fault_flags:02x}  temp={t.temp_c:5.1f}"
                )
                n += 1
                if args.count and n >= args.count:
                    break
        except KeyboardInterrupt:
            pass
    return 0


def cmd_stress(args: argparse.Namespace) -> int:
    """PR-2 gold: inject setpoints at --hz for --seconds; count telem."""
    period = 1.0 / args.hz
    mode = _MODE[args.mode.lower()]
    deadline = time.monotonic() + args.seconds
    telem_seqs: list[int] = []
    tx = 0
    with YawLink(args.port, args.baud, timeout=0.01) as link:
        next_t = time.monotonic()
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_t:
                # Small sine so the bench moves visibly but stays in travel.
                phase = tx * 0.05
                angle = 0.3 * math.sin(phase)  # ~±17 deg
                link.send_setpoint(angle, mode=mode)
                tx += 1
                next_t += period
                if next_t < now - period:
                    next_t = now + period
            for msg_type, payload in link.poll():
                if msg_type != 0x21:
                    continue
                t = motor_pb2.YawTelemetry()
                t.ParseFromString(payload)
                telem_seqs.append(t.seq)
            # Pace lightly when ahead of schedule.
            sleep_for = next_t - time.monotonic()
            if sleep_for > 0.0005:
                time.sleep(min(sleep_for, 0.002))

        # Drain a bit more telemetry after TX stops.
        drain_end = time.monotonic() + 0.5
        while time.monotonic() < drain_end:
            for msg_type, payload in link.poll():
                if msg_type != 0x21:
                    continue
                t = motor_pb2.YawTelemetry()
                t.ParseFromString(payload)
                telem_seqs.append(t.seq)
            time.sleep(0.001)

    drops = 0
    if len(telem_seqs) >= 2:
        for a, b in zip(telem_seqs, telem_seqs[1:]):
            if b != ((a + 1) & 0xFFFFFFFF):
                # Count gap size if monotonic-ish.
                gap = (b - a) & 0xFFFFFFFF
                if 1 < gap < 100000:
                    drops += gap - 1
                else:
                    drops += 1

    s = link.stats
    print(
        f"tx={tx}  telem_frames={len(telem_seqs)}  "
        f"telem_seq_gaps={drops}  "
        f"rx_ok={s['rx_ok']}  rx_crc_err={s['rx_crc_err']}  "
        f"rx_decode_err={s['rx_decode_err']}"
    )
    ok = (
        s["rx_crc_err"] == 0
        and s["rx_decode_err"] == 0
        and drops == 0
        and len(telem_seqs) > 0
    )
    print("pass" if ok else "FAIL")
    return 0 if ok else 1


def cmd_idle(args: argparse.Namespace) -> int:
    """Do not send setpoints; watch telemetry for stale hold."""
    with YawLink(args.port, args.baud) as link:
        t0 = link.read_telemetry(1.0)
        if t0 is None:
            print("no initial telemetry", file=sys.stderr)
            return 1
        print(f"start angle={_deg(t0.angle_rad):.2f}deg faults=0x{t0.fault_flags:x}")
        time.sleep(args.ms / 1000.0)
        t1 = link.read_telemetry(1.0)
        if t1 is None:
            print("no telemetry after idle", file=sys.stderr)
            return 1
        print(f"after {args.ms}ms angle={_deg(t1.angle_rad):.2f}deg faults=0x{t1.fault_flags:x}")
    return 0


def cmd_fault_limit(args: argparse.Namespace) -> int:
    angle = math.radians(args.angle_deg)
    with YawLink(args.port, args.baud) as link:
        link.drain_rx()
        link.send_setpoint(angle, mode=motor_pb2.YAW_MODE_LOCKED)
        t = link.wait_telemetry(
            lambda x: bool(x.fault_flags & motor_pb2.YAW_FAULT_LIMIT),
            wait_s=0.5,
            fresh=False,
        )
        if t is None:
            t = link.collect_latest(duration_s=0.3, fresh=False)
        if t is None:
            print("no telemetry", file=sys.stderr)
            return 1
        print(f"angle={_deg(t.angle_rad):.2f}deg faults=0x{t.fault_flags:x}")
        limited = bool(t.fault_flags & motor_pb2.YAW_FAULT_LIMIT)
        print("LIMIT set" if limited else "LIMIT not set")
        return 0 if limited else 1


def cmd_clear(args: argparse.Namespace) -> int:
    """#14: clear latched faults via YawSetpoint mode=CLEAR_FAULT."""
    with YawLink(args.port, args.baud) as link:
        link.drain_rx()
        seq = link.send_setpoint(0.0, mode=motor_pb2.YAW_MODE_CLEAR_FAULT)
        print(f"tx clear seq={seq} mode=CLEAR_FAULT")
        t = link.wait_telemetry(
            lambda x: x.fault_flags == 0, wait_s=0.5, fresh=False
        )
        if t is None:
            t = link.read_telemetry(wait_s=0.2, fresh=False)
            print("no telemetry with faults=0 within 0.5 s", file=sys.stderr)
            if t is not None:
                print(
                    f"telemetry seq={t.seq} angle={_deg(t.angle_rad):.2f}deg "
                    f"faults=0x{t.fault_flags:x}"
                )
            return 1
        print(
            f"telemetry seq={t.seq} angle={_deg(t.angle_rad):.2f}deg "
            f"faults=0x{t.fault_flags:x}"
        )
        print("faults cleared")
        return 0


def cmd_pitch_setpoint(args: argparse.Namespace) -> int:
    """#33: PitchSetpoint (needs firmware CONFIG_PITCH_AXIS=y)."""
    mode = _PITCH_MODE[args.mode.lower()]
    angle = math.radians(args.angle_deg) if args.deg else args.angle
    with YawLink(args.port, args.baud) as link:
        link.drain_rx()
        seq = link.send_pitch_setpoint(angle, mode=mode)
        print(f"tx pitch setpoint seq={seq} angle_rad={angle:.4f} mode={args.mode}")
        if args.mode.lower() == "passive":
            t = link.read_pitch_telemetry(wait_s=0.3, fresh=False)
            if t is None:
                print("no pitch telemetry within 0.3 s", file=sys.stderr)
                return 1
            print(
                f"pitch telemetry seq={t.seq} angle={_deg(t.angle_rad):.2f}deg "
                f"vel={t.velocity:.3f} faults=0x{t.fault_flags:x}"
            )
            return 0
        # Keep-alive: firmware stale-holds 250 ms after the last accepted
        # packet once traj is idle. One-shot TX used to freeze mid-settle.
        t0 = time.monotonic()
        last_tx = t0
        t = None
        while time.monotonic() - t0 < args.settle_s:
            if time.monotonic() - last_tx >= 0.10:
                seq = link.send_pitch_setpoint(angle, mode=mode)
                last_tx = time.monotonic()
            got = link.read_pitch_telemetry(wait_s=0.05, fresh=False)
            if got is not None:
                t = got
        if t is None:
            print(
                f"no pitch telemetry within {args.settle_s:.1f} s "
                "(is CONFIG_PITCH_AXIS=y on the board?)",
                file=sys.stderr,
            )
            return 1
        err_deg = _deg(t.angle_rad - angle)
        print(
            f"pitch telemetry seq={t.seq} angle={_deg(t.angle_rad):.2f}deg "
            f"err={err_deg:+.2f}deg vel={t.velocity:.3f} faults=0x{t.fault_flags:x}"
        )
    return 0


def cmd_pitch_stream(args: argparse.Namespace) -> int:
    n = 0
    with YawLink(args.port, args.baud) as link:
        try:
            for t in link.iter_pitch_telemetry():
                print(
                    f"seq={t.seq:6d}  angle={_deg(t.angle_rad):7.2f}deg  "
                    f"vel={t.velocity:7.3f}  iq={t.iq:6.3f}  "
                    f"faults=0x{t.fault_flags:02x}  temp={t.temp_c:5.1f}"
                )
                n += 1
                if args.count and n >= args.count:
                    break
        except KeyboardInterrupt:
            pass
    return 0


def cmd_pitch_clear(args: argparse.Namespace) -> int:
    with YawLink(args.port, args.baud) as link:
        link.drain_rx()
        seq = link.send_pitch_setpoint(0.0, mode=motor_pb2.PITCH_MODE_CLEAR_FAULT)
        print(f"tx pitch clear seq={seq} mode=CLEAR_FAULT")
        t = link.wait_pitch_telemetry(
            lambda x: x.fault_flags == 0, wait_s=0.5, fresh=False
        )
        if t is None:
            t = link.read_pitch_telemetry(wait_s=0.2, fresh=False)
            print("no pitch telemetry with faults=0 within 0.5 s", file=sys.stderr)
            if t is not None:
                print(
                    f"pitch telemetry seq={t.seq} angle={_deg(t.angle_rad):.2f}deg "
                    f"faults=0x{t.fault_flags:x}"
                )
            return 1
        print(
            f"pitch telemetry seq={t.seq} angle={_deg(t.angle_rad):.2f}deg "
            f"faults=0x{t.fault_flags:x}"
        )
        print("pitch faults cleared")
        return 0


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(prog="yaw-cli", description="G431 yaw UART bench CLI")
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("setpoint", help="Send one YawSetpoint")
    _add_port(p)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--angle", type=float, help="radians")
    g.add_argument("--angle-deg", type=float, dest="angle_deg")
    p.add_argument("--deg", action="store_true", help="(--angle is degrees)")
    p.add_argument("--mode", default="locked", choices=list(_MODE))
    p.add_argument(
        "--settle-s",
        type=float,
        default=8.0,
        help="max seconds to wait for angle settle (default 8)",
    )
    p.add_argument(
        "--settle-tol-deg",
        type=float,
        default=3.0,
        help="settle band ±deg around target (default 3)",
    )
    p.set_defaults(func=cmd_setpoint)

    p = sub.add_parser("stream", help="Print YawTelemetry")
    _add_port(p)
    p.add_argument("--count", type=int, default=0, help="stop after N frames (0=forever)")
    p.set_defaults(func=cmd_stream)

    p = sub.add_parser("stress", help="200 Hz setpoint soak (PR-2 gold)")
    _add_port(p)
    p.add_argument("--hz", type=float, default=200.0)
    p.add_argument("--seconds", type=float, default=60.0)
    p.add_argument("--mode", default="locked", choices=list(_MODE))
    p.set_defaults(func=cmd_stress)

    p = sub.add_parser("idle", help="No TX; observe stale window")
    _add_port(p)
    p.add_argument("--ms", type=int, default=800)
    p.set_defaults(func=cmd_idle)

    p = sub.add_parser("fault-limit", help="Command past travel; expect LIMIT")
    _add_port(p)
    p.add_argument("--angle-deg", type=float, default=180.0)
    p.set_defaults(func=cmd_fault_limit)

    p = sub.add_parser("clear", help="Clear latched faults (#14)")
    _add_port(p)
    p.set_defaults(func=cmd_clear)

    p = sub.add_parser(
        "pitch-setpoint",
        help="Send one PitchSetpoint (#33; needs CONFIG_PITCH_AXIS=y)",
    )
    _add_port(p)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--angle", type=float, help="radians")
    g.add_argument("--angle-deg", type=float, dest="angle_deg")
    p.add_argument("--deg", action="store_true", help="(--angle is degrees)")
    p.add_argument("--mode", default="locked", choices=list(_PITCH_MODE))
    p.add_argument(
        "--settle-s",
        type=float,
        default=3.0,
        help="seconds to stream keep-alive setpoints + wait for telemetry "
        "(default 3; firmware stale-holds 250 ms after last packet)",
    )
    p.set_defaults(func=cmd_pitch_setpoint)

    p = sub.add_parser("pitch-stream", help="Print PitchTelemetry (#33)")
    _add_port(p)
    p.add_argument("--count", type=int, default=0, help="stop after N frames (0=forever)")
    p.set_defaults(func=cmd_pitch_stream)

    p = sub.add_parser("pitch-clear", help="Clear latched pitch faults (#33)")
    _add_port(p)
    p.set_defaults(func=cmd_pitch_clear)

    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    # Normalize setpoint angle when --angle-deg used without --deg flag.
    if args.cmd in ("setpoint", "pitch-setpoint") and getattr(
        args, "angle_deg", None
    ) is not None:
        args.angle = args.angle_deg
        args.deg = True
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
