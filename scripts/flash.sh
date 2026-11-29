#!/usr/bin/env bash
# 清掉本机 OpenCV CGO_*，避免 TinyGo 0.44 标准库被污染。
set -euo pipefail
cd "$(dirname "$0")/.."
TARGET="${1:-./firmware/app/akeman}"
TGT=bluepill
case "$TARGET" in
*firmware/app/follow|*/follow)
	TGT=./targets/bluepill-follow.json
	;;
*firmware/app/akeman|*/akeman|*firmware/app/arcade|*/arcade|*firmware/app/tt|*/tt)
	TGT=./targets/bluepill-4k.json
	;;
esac
env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH \
  tinygo flash -target="$TGT" "$TARGET"
