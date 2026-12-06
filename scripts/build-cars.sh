#!/usr/bin/env bash
# 构建 AkeMan / Arcade / TT 固件并打印尺寸摘要（-size short）。
# 预算：Flash <=63,000B、RAM <=12,288B（STM32F103C8T6 为 64KB/20KB，留余量）。
# 产物写入 /tmp，不进仓库；实车烧录见 scripts/flash-*.sh。
set -euo pipefail

# 统一切到仓库根目录，保证相对包路径 ./firmware/<car> 正确。
cd "$(dirname "$0")/.."

# 清掉本机 OpenCV CGO_*，避免 TinyGo 0.44 标准库被污染。
TG=(env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH tinygo)

# 预检 TinyGo F103 节拍补丁（TIM4→TIM1），避免电机 PWM 覆盖系统 Sleep 节拍
TINYGOROOT="$("${TG[@]}" env TINYGOROOT)"
if ! grep -q 'initTickTimer(&machine.TIM1)' "$TINYGOROOT/src/runtime/runtime_stm32f103.go"; then
	echo "ERROR: TinyGo F103 tick patch missing (expected initTickTimer(&machine.TIM1))." >&2
	echo "Run: sudo ./scripts/patch-tinygo-f103-tick.sh" >&2
	exit 1
fi

# 三车依次构建；任一步失败由 set -e 立即终止，不会带着半套产物继续。
"${TG[@]}" build -target=./targets/bluepill-4k.json -size short -o /tmp/akeman.elf ./firmware/app/akeman
"${TG[@]}" build -target=./targets/bluepill-4k.json -size short -o /tmp/arcade.elf ./firmware/app/arcade
"${TG[@]}" build -target=./targets/bluepill-4k.json -size short -o /tmp/tt.elf ./firmware/app/tt
"${TG[@]}" build -target=./targets/bluepill-follow.json -size short -o /tmp/follow.elf ./firmware/app/follow
