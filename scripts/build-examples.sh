#!/usr/bin/env bash
# 构建 firmware/examples 下全部单外设示例（不烧录、不进仓库）。
# 两车生产固件见 scripts/build-cars.sh。
set -euo pipefail

cd "$(dirname "$0")/.."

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
  motor_bisect
  speed_pid_tune
  turn_calib
  sonar
  line
  mpu6050
  servo
  servo_ps2
  encoder watchdog_dma
)

TG=(env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH tinygo)

for name in "${examples[@]}"; do
  echo "== build example: $name =="
  "${TG[@]}" build -target=bluepill -size short \
    -o "/tmp/tinygo-example-$name.elf" "./firmware/examples/$name"
done

echo "== OK: ${#examples[@]} examples built =="
