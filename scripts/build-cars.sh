#!/usr/bin/env bash
# 兼容别名：统一委托给 scripts/build.sh。
exec "$(dirname "$0")/build.sh" "$@"
