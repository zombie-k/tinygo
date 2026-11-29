#!/usr/bin/env bash
# 构建并烧录 TT 固件到 STM32F103C8T6（bluepill）。
# 通过 SWD 烧录；一次只接一辆车，避免同时连着两个目标导致选错设备。
set -euo pipefail

cd "$(dirname "$0")/.."

env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH \
  tinygo flash -target=./targets/bluepill-4k.json ./firmware/app/tt
