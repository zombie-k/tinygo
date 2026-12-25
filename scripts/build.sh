#!/usr/bin/env bash
# 编译双车 STM32F103 固件（akeman / arcade）并自动执行 63KB Flash / 12KB RAM 硬预算门禁。
# 可选传 --examples 同步编译全部 6 个核心带板冒烟示例。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
ROOT="$(dirname "${SCRIPT_DIR}")"
cd "${ROOT}"

# shellcheck source=scripts/_tinygo.sh
source "${SCRIPT_DIR}/_tinygo.sh"

BUILD_EXAMPLES=0
OUT_DIR="${OUT_DIR:-/tmp}"
for arg in "$@"; do
	case "${arg}" in
	--examples)
		BUILD_EXAMPLES=1
		;;
	-h|--help)
		cat <<'EOF'
用法: ./scripts/build.sh [--examples]
环境变量: OUT_DIR=/tmp (ELF 输出目录)
EOF
		exit 0
		;;
	*)
		echo "ERROR: unknown argument: ${arg}" >&2
		exit 2
		;;
	esac
done

check_f103_tim1_tick_patch

AKEMAN_ELF="${OUT_DIR}/akeman.elf"
ARCADE_ELF="${OUT_DIR}/arcade.elf"

echo "== Building AkeMan (bluepill-4k.json) =="
"${TINYGO_CLEAN[@]}" tinygo build -target=./targets/bluepill-4k.json -size short -o "${AKEMAN_ELF}" ./firmware/app/akeman
echo "== Building Arcade (bluepill-4k.json) =="
"${TINYGO_CLEAN[@]}" tinygo build -target=./targets/bluepill-4k.json -size short -o "${ARCADE_ELF}" ./firmware/app/arcade

echo ""
echo "== Flash / Static RAM Budget Gate (<= 63,000 B Flash, <= 12,288 B RAM) =="
check_elf_budget "${AKEMAN_ELF}" "${DEFAULT_MAX_FLASH_BYTES}" "${DEFAULT_MAX_RAM_BYTES}"
check_elf_budget "${ARCADE_ELF}" "${DEFAULT_MAX_FLASH_BYTES}" "${DEFAULT_MAX_RAM_BYTES}"

if (( BUILD_EXAMPLES == 1 )); then
	echo ""
	echo "== Building 6 Core Hardware Smoke Examples =="
	for ex in motor servo mpu6050 sonar ps2 oled; do
		ex_elf="${OUT_DIR}/example-${ex}.elf"
		"${TINYGO_CLEAN[@]}" tinygo build -target=bluepill -size short -o "${ex_elf}" "./firmware/examples/${ex}"
		check_elf_budget "${ex_elf}" "${DEFAULT_MAX_FLASH_BYTES}" "${DEFAULT_MAX_RAM_BYTES}"
	done
fi

echo ""
echo "OK: ${AKEMAN_ELF} ${ARCADE_ELF}"
