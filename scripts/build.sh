#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
CLEAN=(env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH)
"${CLEAN[@]}" tinygo build -target=./targets/bluepill-4k.json -size short -o /tmp/akeman.elf ./firmware/app/akeman
"${CLEAN[@]}" tinygo build -target=./targets/bluepill-4k.json -size short -o /tmp/arcade.elf ./firmware/app/arcade
"${CLEAN[@]}" tinygo build -target=./targets/bluepill-4k.json -size short -o /tmp/tt.elf ./firmware/app/tt
"${CLEAN[@]}" tinygo build -target=./targets/bluepill-follow.json -size short -o /tmp/follow.elf ./firmware/app/follow
echo "OK: /tmp/akeman.elf /tmp/arcade.elf /tmp/tt.elf /tmp/follow.elf"
