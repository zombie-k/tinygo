#!/usr/bin/env bash
# 构建并烧录 STM32F103C8T6（Blue Pill）固件：
#   - 原生支持 akeman | arcade 短名（自动绑定 targets/bluepill-4k.json 4KB 栈配置）；
#   - 支持完整包路径（如 ./firmware/examples/oled）；
#   - 默认走 ST-Link SWD（openocd / tinygo flash），加 --uart [设备] [--unlock] 走 stm32flash。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
ROOT="$(dirname "${SCRIPT_DIR}")"
cd "${ROOT}"

# shellcheck source=scripts/_tinygo.sh
source "${SCRIPT_DIR}/_tinygo.sh"

usage() {
	cat <<'EOF'
用法:
  ./scripts/flash.sh [akeman|arcade|固件路径]
  ./scripts/flash.sh --uart [串口设备] [--unlock] [akeman|arcade|固件路径]

示例:
  ./scripts/flash.sh akeman
  ./scripts/flash.sh arcade
  ./scripts/flash.sh ./firmware/examples/oled
  ./scripts/flash.sh --uart /dev/ttyUSB0 --unlock arcade
EOF
}

MODE="swd"
UART_PORT="/dev/ttyUSB0"
UNLOCK=0
TARGET=""

while [[ $# -gt 0 ]]; do
	case "$1" in
	-h|--help)
		usage
		exit 0
		;;
	--uart)
		MODE="uart"
		shift
		if [[ $# -gt 0 && "$1" == /dev/* ]]; then
			UART_PORT="$1"
			shift
		fi
		;;
	--unlock)
		UNLOCK=1
		shift
		;;
	-*)
		echo "ERROR: unknown option: $1" >&2
		usage >&2
		exit 2
		;;
	*)
		if [[ -n "${TARGET}" ]]; then
			echo "ERROR: unexpected argument: $1" >&2
			usage >&2
			exit 2
		fi
		TARGET="$1"
		shift
		;;
	esac
done

if (( UNLOCK == 1 )) && [[ "${MODE}" != "uart" ]]; then
	echo "ERROR: --unlock requires --uart" >&2
	exit 2
fi

TARGET="${TARGET:-akeman}"
TARGET="${TARGET%/}"

case "${TARGET}" in
akeman)
	TARGET="./firmware/app/akeman"
	;;
arcade)
	TARGET="./firmware/app/arcade"
	;;
esac

TGT="bluepill"
case "${TARGET}" in
*firmware/app/*)
	TGT="./targets/bluepill-4k.json"
	;;
esac

check_f103_tim1_tick_patch

if [[ "${MODE}" == "swd" ]]; then
	SWD_KHZ="${SWD_KHZ:-200}"
	if command -v openocd >/dev/null 2>&1; then
		ELF="$(mktemp /tmp/tinygo-flash-XXXXXX.elf)"
		trap 'rm -f "${ELF}"' EXIT
		echo "== build (${TGT}): ${TARGET} -> ${ELF} =="
		"${TINYGO_CLEAN[@]}" tinygo build -target="${TGT}" -size short -o "${ELF}" "${TARGET}"
		check_elf_budget "${ELF}" "${DEFAULT_MAX_FLASH_BYTES}" "${DEFAULT_MAX_RAM_BYTES}"
		echo "== openocd SWD (${SWD_KHZ} kHz): program & verify =="
		openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
			-c "adapter speed ${SWD_KHZ}" \
			-c "program {${ELF}} verify reset exit"
		echo "OK: SWD flashed and verified."
		exit 0
	fi
	exec "${TINYGO_CLEAN[@]}" tinygo flash -target="${TGT}" "${TARGET}"
fi

if ! command -v stm32flash >/dev/null 2>&1; then
	echo "ERROR: stm32flash not found in PATH" >&2
	exit 1
fi
if [[ ! -e "${UART_PORT}" ]]; then
	echo "ERROR: serial port not found: ${UART_PORT}" >&2
	exit 1
fi

BIN="$(mktemp /tmp/tinygo-flash-XXXXXX.bin)"
trap 'rm -f "${BIN}"' EXIT

echo "== build (${TGT}): ${TARGET} -> ${BIN} =="
"${TINYGO_CLEAN[@]}" tinygo build -target="${TGT}" -size short -o "${BIN}" "${TARGET}"

if (( UNLOCK == 1 )); then
	echo "== stm32flash: write-unprotect ${UART_PORT} =="
	stm32flash -u "${UART_PORT}"
	sleep 0.3
fi

echo "== stm32flash: write & verify (${UART_PORT}) =="
stm32flash -w "${BIN}" -v -g 0x0 "${UART_PORT}"
echo "OK: UART flashed and verified."
