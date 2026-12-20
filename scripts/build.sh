#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
CLEAN=(env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH)

# 预检 TinyGo F103 节拍补丁（TIM4→TIM1），避免电机 PWM 覆盖系统 Sleep 节拍
TINYGOROOT="$("${CLEAN[@]}" tinygo env TINYGOROOT)"
if ! grep -q 'initTickTimer(&machine.TIM1)' "$TINYGOROOT/src/runtime/runtime_stm32f103.go"; then
	echo "ERROR: TinyGo F103 tick patch missing (expected initTickTimer(&machine.TIM1))." >&2
	echo "Run: sudo ./scripts/patch-tinygo-f103-tick.sh" >&2
	exit 1
fi

"${CLEAN[@]}" tinygo build -target=./targets/bluepill-4k.json -size short -o /tmp/akeman.elf ./firmware/app/akeman
"${CLEAN[@]}" tinygo build -target=./targets/bluepill-4k.json -size short -o /tmp/arcade-enc.elf ./firmware/app/arcade/enc
"${CLEAN[@]}" tinygo build -target=./targets/bluepill-4k.json -size short -o /tmp/arcade-tt.elf ./firmware/app/arcade/tt
"${CLEAN[@]}" tinygo build -target=./targets/bluepill-4k.json -size short -o /tmp/follow.elf ./firmware/app/follow
echo "OK: /tmp/akeman.elf /tmp/arcade-enc.elf /tmp/arcade-tt.elf /tmp/follow.elf"
