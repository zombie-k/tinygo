#!/usr/bin/env bash
# 构建 firmware/examples 下全部单外设示例（不烧录、不进仓库）。
# 两车生产固件见 scripts/build-cars.sh。
set -euo pipefail

cd "$(dirname "$0")/.."

examples=(
  oled
  ps2
  motor
  sonar
  tracking
  mpu6050
  servo
  encoder
)

for name in "${examples[@]}"; do
  echo "== build example: $name =="
  tinygo build -target=bluepill -size short \
    -o "/tmp/tinygo-example-$name.elf" "./firmware/examples/$name"
done

echo "== OK: ${#examples[@]} examples built =="
