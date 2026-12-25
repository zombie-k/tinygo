#!/usr/bin/env bash
# 全栈自动化验证总门禁：
#   gofmt + 隔离/锁定驱动核验 + Protocol v2 三端一致性 + Go 单测/驱动/-race/构建/可选 ORT +
#   Python 语法/零 Qt 校验/自检/离屏 Qt 与全量单测/Voice NLU 129+ 回归。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
ROOT="$(dirname "${SCRIPT_DIR}")"
cd "${ROOT}"

echo "== 1. gofmt (expect no output) =="
unformatted="$(gofmt -l firmware pkg edge host vision)"
if [ -n "${unformatted}" ]; then
  echo "${unformatted}"
  exit 1
fi

echo "== 2. isolation & locked drivers SHA-256 =="
./scripts/check-isolation.sh

echo "== 3. protocol v2 SSOT check (3-end) =="
python3 scripts/gen-protocol.py --check

echo "== 4. go test: pure packages, firmware & ioctl =="
go test -count=1 \
  ./firmware/control \
  ./firmware/comm \
  ./pkg/protocol \
  ./pkg/relay \
  ./pkg/textfmt \
  ./pkg/transport \
  ./edge/agent \
  ./host/ioctl \
  ./vision/capture \
  ./vision/detect/... \
  ./vision/follow/...

echo "== 5. go test: host-testable firmware drivers =="
go test -count=1 \
  ./firmware/driver/motor \
  ./firmware/driver/servo \
  ./firmware/driver/mpu6050 \
  ./firmware/driver/ps2 \
  ./firmware/driver/sonar \
  ./firmware/driver/line \
  ./firmware/driver/i2cbus

echo "== 6. go test -race: concurrent packages =="
go test -race -count=1 \
  ./pkg/protocol \
  ./pkg/relay \
  ./pkg/transport \
  ./edge/agent \
  ./vision/capture \
  ./vision/detect/... \
  ./vision/follow/...

echo "== 7. go build: edge, ioctl & simstep =="
go build -o /dev/null ./edge/agent
go build -o /dev/null ./host/ioctl
go build -o /dev/null ./vision/follow/cmd/simstep

if [[ "${ORT_CHECK:-0}" == "1" ]] || (command -v pkg-config >/dev/null 2>&1 && pkg-config --exists opencv4); then
  echo "== 7b. go build/test (-tags ort): edge/agent, preview & detect =="
  go build -tags ort -o /dev/null ./edge/agent
  go build -tags ort -o /dev/null ./vision/follow/cmd/preview
  go test -tags ort -count=1 ./vision/detect/...
else
  echo "== 7b. SKIP (-tags ort): opencv4 not found (set ORT_CHECK=1 to enforce) =="
fi

echo "== 8. python: syntax check =="
python3 -m py_compile \
  host/desktop/*.py \
  host/desktop/ui/*.py \
  host/desktop/voice/*.py \
  host/bluetooth/*.py \
  vision/sim/*.py \
  tools/*.py \
  scripts/*.py

echo "== 9. python: zero-Qt gate (ui/gating.py & ui/theme.py) =="
python3 -c '
import builtins, sys
from pathlib import Path
sys.path.insert(0, str(Path("host/desktop").resolve()))
real_import = builtins.__import__
def guard(name, *args, **kwargs):
    if name.startswith(("PyQt", "PySide")):
        raise ImportError(f"blocked Qt import: {name}")
    return real_import(name, *args, **kwargs)
builtins.__import__ = guard
import ui.theme, ui.gating
assert ui.gating.ui_control_matrix({"connected": False, "autotune": {"running": True}})["stop"][0] is True
print("OK: ui/gating.py & ui/theme.py verified zero-Qt")
'

echo "== 10. python: desktop & bluetooth --self-test =="
python3 host/desktop/main.py --self-test
python3 host/bluetooth/btctl.py --self-test

# 优先选用安装了 PyQt5/PySide6 的 Python 解释器运行离屏 Qt 单测（确保 0 skipped）
QT_PYTHON="python3"
if [ -x /usr/bin/python3 ] && /usr/bin/python3 -c "import PyQt5" >/dev/null 2>&1; then
  QT_PYTHON="/usr/bin/python3"
elif python3 -c "import PySide6" >/dev/null 2>&1 || python3 -c "import PyQt5" >/dev/null 2>&1; then
  QT_PYTHON="python3"
fi

echo "== 11. python: desktop (QT_QPA_PLATFORM=offscreen via ${QT_PYTHON}), bluetooth & sim unit tests =="
QT_QPA_PLATFORM=offscreen "${QT_PYTHON}" -m unittest discover -s host/desktop -p 'test_*.py'
python3 -m unittest discover -s host/bluetooth -p 'test_*.py'
python3 -m unittest discover -s vision/sim -p 'test_*.py'

echo "== 12. python: voice NLU rules-only regression =="
python3 tools/eval-voice-nlu.py --mode rules-only

echo "== ALL GATES PASSED =="
