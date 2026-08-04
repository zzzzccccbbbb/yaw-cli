"""Frame encode/decode roundtrip with motor.YawSetpoint."""

from yaw_cli import motor_pb2
from yaw_cli.frame import MSGTYPE_SETPOINT, decode_frame, encode_frame


def test_setpoint_roundtrip():
    sp = motor_pb2.YawSetpoint(
        angle_rad=0.5,
        mode=motor_pb2.YAW_MODE_LOCKED,
        seq=7,
        timestamp_us=123456,
    )
    wire = encode_frame(MSGTYPE_SETPOINT, sp.SerializeToString())
    assert wire.endswith(b"\x00")
    assert 0x00 not in wire[:-1]
    msg_type, payload = decode_frame(wire[:-1])
    assert msg_type == MSGTYPE_SETPOINT
    out = motor_pb2.YawSetpoint()
    out.ParseFromString(payload)
    assert abs(out.angle_rad - 0.5) < 1e-5
    assert out.mode == motor_pb2.YAW_MODE_LOCKED
    assert out.seq == 7
    assert out.timestamp_us == 123456


def test_bad_crc_raises():
    sp = motor_pb2.YawSetpoint(angle_rad=0.1, mode=motor_pb2.YAW_MODE_LOCKED, seq=1)
    wire = bytearray(encode_frame(MSGTYPE_SETPOINT, sp.SerializeToString()))
    # Flip a byte in the COBS body (not delimiter).
    wire[1] ^= 0xFF
    try:
        decode_frame(bytes(wire[:-1]))
        assert False, "expected CRC/decode error"
    except ValueError:
        pass
