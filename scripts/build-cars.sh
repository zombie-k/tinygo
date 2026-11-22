#!/usr/bin/env bash
# 构建两车固件并打印尺寸；预算 Flash <=63,000B、RAM <=12,288B。
set -euo pipefail

cd "$(dirname "$0")/.."

tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade
