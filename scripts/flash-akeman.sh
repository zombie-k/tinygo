#!/usr/bin/env bash
# 兼容别名：统一委托给 scripts/flash.sh（支持 200kHz SWD 与 --uart 串口模式）。
exec "$(dirname "$0")/flash.sh" "$@" ./firmware/app/akeman
