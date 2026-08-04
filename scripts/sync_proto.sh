#!/usr/bin/env bash
# Sync proto/motor.proto from the sibling firmware vendored copy and
# regenerate yaw_cli/motor_pb2.py. Fails if firmware copy is missing or
# differs from the local copy after an intentional update check.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
FIRMWARE_PROTO="${FIRMWARE_PROTO:-$ROOT/../firmware/foc-app/proto/motor.proto}"
LOCAL_PROTO="$ROOT/proto/motor.proto"

if [[ ! -f "$FIRMWARE_PROTO" ]]; then
  echo "ERR: missing $FIRMWARE_PROTO (set FIRMWARE_PROTO=...)" >&2
  exit 1
fi

if [[ "${1:-}" == "--check" ]]; then
  if ! diff -q "$FIRMWARE_PROTO" "$LOCAL_PROTO" >/dev/null; then
    echo "ERR: proto/motor.proto out of sync with firmware" >&2
    diff -u "$FIRMWARE_PROTO" "$LOCAL_PROTO" || true
    exit 1
  fi
  echo "OK: motor.proto matches $FIRMWARE_PROTO"
  exit 0
fi

cp "$FIRMWARE_PROTO" "$LOCAL_PROTO"
echo "copied $FIRMWARE_PROTO -> $LOCAL_PROTO"

if command -v protoc >/dev/null 2>&1; then
  protoc --python_out="$ROOT/yaw_cli" -I "$ROOT/proto" "$LOCAL_PROTO"
elif python3 -c "import grpc_tools.protoc" 2>/dev/null; then
  python3 -m grpc_tools.protoc --python_out="$ROOT/yaw_cli" -I "$ROOT/proto" "$LOCAL_PROTO"
else
  echo "ERR: need protoc or python -m grpc_tools.protoc" >&2
  exit 1
fi
echo "regenerated yaw_cli/motor_pb2.py"
sha256sum "$LOCAL_PROTO" | tee "$ROOT/.proto.hash"
