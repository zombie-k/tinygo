#!/usr/bin/env bash
# 格式检查 + 纯包/驱动测试 + host 构建 + Python 协议测试。
# 不含实车验证；两车构建见 scripts/build-cars.sh。
set -euo pipefail

cd "$(dirname "$0")/.."

echo "== gofmt (expect no output) =="
unformatted="$(gofmt -l firmware pkg host)"
if [ -n "$unformatted" ]; then
  echo "$unformatted"
  exit 1
fi

echo "== go test: pure packages =="
go test -count=1 \
  ./firmware/internal/control \
  ./firmware/internal/comm \
  ./pkg/protocol \
  ./pkg/textfmt

echo "== go test: host-testable drivers =="
go test -count=1 \
  ./firmware/internal/drivers/oled/fb \
  ./firmware/internal/drivers/servo \
  ./firmware/internal/drivers/mpu6050 \
  ./firmware/internal/drivers/ps2/buttons

echo "== go build: host =="
go build ./host/ioctl ./host/pi4b ./host/gamepad

echo "== python: host/gui protocol tests =="
python3 -m unittest discover -s host/gui -p 'test_*.py'

echo "== OK =="
