#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
exec env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u CGO_CXXFLAGS \
  -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH \
  tinygo flash -target=bluepill ./examples/mpu "$@"
