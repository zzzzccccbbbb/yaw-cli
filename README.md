# yaw-cli (#12)

PC bench tool for the Harness STM32G431 yaw FOC link. Speaks the same
geist wire format as `firmware/foc-app` and `harness/device/src/yaw.rs`:

```
inner = [msg_type] [protobuf] [crc16-CCITT big-endian]
wire  = COBS(inner) ++ 0x00
```

`msg_type`: yaw setpoint `0x20`, yaw telemetry `0x21`; with
`CONFIG_PITCH_AXIS=y` also pitch setpoint `0x22`, pitch telemetry `0x23`
(#33). Default UART **115200 8N1**
on USART2 **PA2(TX)/PA3(RX)** (USB-TTL to the G431; no Tiny1126B required).

This repo is a **sibling** of `firmware/` under `~/workflows/` — it is **not**
part of the Zephyr west workspace.

## Setup

```bash
cd ~/workflows/yaw-cli
python3 -m venv .venv && source .venv/bin/activate   # optional
pip install -e ".[dev]"
pytest -q
```

Sync `motor.proto` from firmware (copy + regenerate stub):

```bash
chmod +x scripts/sync_proto.sh
./scripts/sync_proto.sh          # copy + regenerate
./scripts/sync_proto.sh --check  # CI drift guard
```

Needs `protoc` **or** `python -m grpc_tools.protoc` (generation only; runtime
depends only on `protobuf` + `pyserial`).

## Usage

`--port` is **required** (no silent `/dev/ttyUSB0` guess):

```bash
# one move (degrees)
python -m yaw_cli setpoint --port /dev/ttyUSB0 --angle-deg 30 --mode locked

# live telemetry
python -m yaw_cli stream --port /dev/ttyUSB0 --count 20

# PR-2 gold: 200 Hz × 60 s (IRQ firmware recommended)
python -m yaw_cli stress --port /dev/ttyUSB0 --hz 200 --seconds 60

# stale window / limit fault helpers
python -m yaw_cli idle --port /dev/ttyUSB0 --ms 800
python -m yaw_cli fault-limit --port /dev/ttyUSB0 --angle-deg 180

# #33 pitch topics (firmware must be built with -DCONFIG_PITCH_AXIS=y)
python -m yaw_cli pitch-stream --port /dev/ttyUSB0 --count 5
python -m yaw_cli pitch-setpoint --port /dev/ttyUSB0 --angle-deg 10
python -m yaw_cli pitch-clear --port /dev/ttyUSB0
```

Windows: `--port COM7`. WSL: `--port /dev/ttyUSB0` or `/dev/ttyACM0`.

Setpoint `seq` is assigned automatically (monotonic uint32 from 1). Telemetry
`seq` is independent (per-frame counter on the G431) — do not treat it as an
echo of the setpoint seq.

## Layout

| Path | Role |
|------|------|
| `yaw_cli/cobs.py` / `crc16.py` | Match `geist-zephyr` C |
| `yaw_cli/frame.py` / `link.py` | Wire + pyserial |
| `yaw_cli/motor_pb2.py` | Generated from `proto/motor.proto` |
| `proto/motor.proto` | Copy of `firmware/foc-app/proto/motor.proto` |
| `tests/` | Vectors from `geist-zephyr/tests` |

## Firmware tip

For high-rate stress, flash foc-app with IRQ RX:

```bash
west build -b stm32g431cb_motor foc-app -- -DCONFIG_YAW_CARRIER_RX_IRQ=y
```
