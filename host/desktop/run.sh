#!/usr/bin/env bash
# 启动唯一原生 Qt 桌面上位机（支持直连串口与树莓派 udp://）。
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
PY="${TINYGO_UI_PYTHON:-/usr/bin/python3}"
if [[ ! -x "$PY" ]]; then
  PY="$(command -v python3)"
fi
if [[ -d "$HERE/_pydeps" ]]; then
  export PYTHONPATH="$HERE/_pydeps${PYTHONPATH:+:$PYTHONPATH}"
fi
exec "$PY" "$HERE/main.py" "$@"
