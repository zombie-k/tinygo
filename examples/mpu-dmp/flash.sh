#!/usr/bin/env bash
# 清掉本机 CGO_*，避免 TinyGo 0.44 把 OpenCV 头文件污染进标准库编译。
set -euo pipefail
cd "$(dirname "$0")/../.."
env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH \
  tinygo flash -target=bluepill ./examples/mpu-dmp
