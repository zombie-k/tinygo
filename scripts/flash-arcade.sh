#!/usr/bin/env bash
# 构建并烧录 Arcade 固件到 STM32F103C8T6（bluepill）。
# 通过 SWD 烧录；一次只接一辆车，避免同时连着两个目标导致选错设备。
set -euo pipefail

# 统一切到仓库根目录，保证 ./firmware/app/arcade 包路径正确。
cd "$(dirname "$0")/.."

# tinygo flash 会先构建再下载，失败时 set -e 直接退出。
env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH \
  tinygo flash -target=./targets/bluepill-4k.json ./firmware/app/arcade
