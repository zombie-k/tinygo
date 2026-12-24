#!/usr/bin/env bash
# 上位机/纯逻辑验证流水线：gofmt + 可主机测试的 Go 包 + host 构建 +
# Python 协议/工具测试（desktop/bluetooth/gui）。不烧录、不跑实车；双车生产固件构建见 scripts/build.sh。
set -euo pipefail

# 统一切到仓库根目录，后续相对路径与 go 包路径才成立。
cd "$(dirname "$0")/.."

# 1) 格式门禁：任何未 gofmt 的文件都会打印并以 1 退出。
echo "== gofmt (expect no output) =="
unformatted="$(gofmt -l firmware pkg edge host vision)"
if [ -n "$unformatted" ]; then
  echo "$unformatted"
  exit 1
fi

# 2) 纯逻辑包：不依赖 machine/外设，可在主机直接跑单测。
echo "== go test: pure packages =="
go test -count=1 \
  ./firmware/control \
  ./firmware/comm \
  ./pkg/protocol \
  ./pkg/relay \
  ./pkg/textfmt \
  ./firmware/internal/apprun \
  ./edge/agent \
  ./host/ioctl \
  ./vision/capture \
  ./vision/detect/... \
  ./vision/follow/...

# 3) 驱动中可主机测试的部分（纯算法/编解码，不碰硬件寄存器）。
echo "== go test: host-testable drivers =="
go test -count=1 \
  ./firmware/driver/motor \
  ./firmware/driver/servo \
  ./firmware/driver/mpu6050 \
  ./firmware/driver/ps2 \
  ./firmware/driver/sonar \
  ./firmware/driver/line \
  ./firmware/driver/i2cbus

# 3b) 上位机共享串口/UDP 传输、帧队列与并发核心包的竞态检测单元测试。
echo "== go test -race: concurrent packages =="
go test -race -count=1 ./pkg/protocol ./pkg/relay ./pkg/transport ./edge/agent ./vision/capture ./vision/detect/... ./vision/follow/...

# 4) 上位机 Go 工具编译检查（不运行、不需要串口）。
echo "== go build: edge, host & simstep =="
go build ./edge/agent ./host/ioctl ./host/gamepad ./vision/follow/cmd/simstep

# 4b) 可选 -tags ort 视觉编译与检测器测试（本机检测到 opencv4 或显式 ORT_CHECK=1 时执行）。
if [[ "${ORT_CHECK:-0}" == "1" ]] || (command -v pkg-config >/dev/null 2>&1 && pkg-config --exists opencv4); then
  echo "== go build/test (-tags ort): edge/agent, preview & detect =="
  go build -tags ort ./edge/agent ./vision/follow/cmd/preview
  go test -tags ort -count=1 ./vision/detect/...
else
  echo "== SKIP (-tags ort): opencv4 not found (set ORT_CHECK=1 to enforce) =="
fi

# 5) Python 语法/协议自检与单元测试；不需要 pyserial/matplotlib/显示器。
echo "== protocol: schema check =="
python3 scripts/gen-protocol.py --check

echo "== python: syntax =="
python3 -m py_compile host/desktop/*.py host/desktop/ui/*.py host/desktop/voice/*.py host/bluetooth/*.py vision/sim/*.py scripts/gen-protocol.py scripts/quantize-yolo-int8.py scripts/pi-gpio-check.py scripts/eval-voice-nlu.py

echo "== python: desktop self-test =="
python3 host/desktop/main.py --self-test

echo "== python: bluetooth self-test =="
python3 host/bluetooth/btctl.py --self-test

echo "== python: protocol/bluetooth/sim unit tests =="
python3 -m unittest discover -s host/desktop -p 'test_*.py'
python3 -m unittest discover -s host/bluetooth -p 'test_*.py'
python3 -m unittest discover -s vision/sim -p 'test_*.py'

echo "== python: voice NLU V2 rules-only regression =="
python3 scripts/eval-voice-nlu.py --mode rules-only

# 6) 示例不参与双车生产构建；单独用 scripts/build-examples.sh 验证。
echo "== OK =="
