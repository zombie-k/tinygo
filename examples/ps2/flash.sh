#!/usr/bin/env bash
# 清除本机 OpenCV CGO_*，避免 TinyGo 0.44 把 -I/usr/include 灌进 runtime C 编译。
set -euo pipefail
cd "$(dirname "$0")/../.."
exec env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u CGO_CXXFLAGS \
  -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH \
  tinygo flash -target=bluepill ./examples/ps2 "$@"
