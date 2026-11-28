#!/usr/bin/env bash
# 用系统 Python + 本地 _pydeps 启动上位机（避开 conda 无 Xft 的 Tk）。
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
DEPS="$HERE/_pydeps"
PY="${TINYGO_UI_PYTHON:-/usr/bin/python3}"

if [[ ! -x "$PY" ]]; then
  echo "ERROR: python not found: $PY" >&2
  exit 1
fi
if [[ ! -d "$DEPS" ]]; then
  echo "ERROR: missing $DEPS" >&2
  echo "Install once:" >&2
  echo "  $PY -m pip install -t $DEPS -r $HERE/requirements.txt" >&2
  exit 1
fi

export PYTHONPATH="$DEPS${PYTHONPATH:+:$PYTHONPATH}"
exec "$PY" "$HERE/main.py" "$@"
