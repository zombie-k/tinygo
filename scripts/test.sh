#!/usr/bin/env bash
# 上位机/纯逻辑验证流水线：gofmt + 可主机测试的 Go 包 + host 构建 +
# Python 协议测试。不烧录、不跑实车；两车固件构建见 scripts/build-cars.sh。
set -euo pipefail

# 统一切到仓库根目录，后续相对路径与 go 包路径才成立。
cd "$(dirname "$0")/.."

# 1) 格式门禁：任何未 gofmt 的文件都会打印并以 1 退出。
echo "== gofmt (expect no output) =="
unformatted="$(gofmt -l firmware pkg host)"
if [ -n "$unformatted" ]; then
  echo "$unformatted"
  exit 1
fi

# 2) 纯逻辑包：不依赖 machine/外设，可在主机直接跑单测。
echo "== go test: pure packages =="
go test -count=1 \
  ./firmware/internal/control \
  ./firmware/internal/comm \
  ./pkg/protocol \
  ./pkg/textfmt

# 3) 驱动中可主机测试的部分（纯算法/编解码，不碰硬件寄存器）。
echo "== go test: host-testable drivers =="
go test -count=1 \
  ./firmware/internal/drivers/motor \
  ./firmware/internal/drivers/oled \
  ./firmware/internal/drivers/oled/fb \
  ./firmware/internal/drivers/servo \
  ./firmware/internal/drivers/mpu6050 \
  ./firmware/internal/drivers/ps2/buttons

# 3b) 上位机共享串口/帧队列的单元测试（fake serial port）。
echo "== go test: host link =="
go test -count=1 ./host/internal/link

# 4) 上位机 Go 工具编译检查（不运行、不需要串口）。
echo "== go build: host =="
go build ./host/ioctl ./host/pi4b ./host/gamepad

# 5) Python 帧编解码/遥测金标测试；不需要 pyserial/matplotlib。
echo "== python: host/gui protocol tests =="
python3 -m unittest discover -s host/gui -p 'test_*.py'

echo "== OK =="
