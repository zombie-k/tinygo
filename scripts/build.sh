#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
CLEAN=(env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH)
"${CLEAN[@]}" tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
"${CLEAN[@]}" tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade
"${CLEAN[@]}" tinygo build -target=bluepill -size short -o /tmp/follow.elf ./firmware/follow
echo "OK: /tmp/akeman.elf /tmp/arcade.elf /tmp/follow.elf"
