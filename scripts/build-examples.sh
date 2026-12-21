#!/usr/bin/env bash
# 构建 firmware/examples 下全部单外设示例（不烧录、不进仓库）。
# 双车生产固件见 scripts/build.sh。
set -euo pipefail

cd "$(dirname "$0")/.."

CLEAN=(env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH)

# 预检 TinyGo F103 节拍补丁（TIM4→TIM1），避免电机 PWM 示例覆盖系统 Sleep 节拍
TINYGOROOT="$("${CLEAN[@]}" tinygo env TINYGOROOT)"
if ! grep -q 'initTickTimer(&machine.TIM1)' "$TINYGOROOT/src/runtime/runtime_stm32f103.go"; then
  echo "ERROR: TinyGo F103 tick patch missing (expected initTickTimer(&machine.TIM1))." >&2
  echo "Run: sudo ./scripts/patch-tinygo-f103-tick.sh" >&2
  exit 1
fi

examples=(
  oled
  oled_demo
  bluetooth
  ps2
  motor
  motor_l298n
  motor_lr
  manual_ps2
  manual_motor_sonar
  motor_calib
  speed_pid_tune
  turn_calib
  sonar
  line
  mpu6050
  servo
  servo_ps2
  encoder
  watchdog_dma
)

TG=("${CLEAN[@]}" tinygo)

for name in "${examples[@]}"; do
  echo "== build example: $name =="
  "${TG[@]}" build -target=bluepill -size short \
    -o "/tmp/tinygo-example-$name.elf" "./firmware/examples/$name"
done

echo "== OK: ${#examples[@]} examples built =="
