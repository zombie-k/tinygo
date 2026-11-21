#!/usr/bin/env bash
# 本例程不依赖 CGO。若 shell 里残留 OpenCV 的 CGO_CPPFLAGS（含 -I/usr/include），
# 会污染 TinyGo 编译 runtime 小 C 文件时的头文件搜索，导致 gnu/stubs.h 找不到。
set -euo pipefail
cd "$(dirname "$0")/../.."
exec env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u CGO_CXXFLAGS \
  -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH \
  tinygo flash -target=bluepill ./examples/oleddma "$@"
