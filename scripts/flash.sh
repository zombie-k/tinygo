#!/usr/bin/env bash
# 构建并烧录 STM32F103C8T6（Blue Pill）固件：
#   - 默认走 ST-Link SWD（tinygo flash），自动匹配各生产固件的 4KB 栈 target JSON；
#   - 加 --uart [端口] 改走串口 ROM Bootloader（stm32flash，需 BOOT0=1 + RESET），
#     适用于兼容片 SWD 擦写失败或写保护救砖。
# 始终清掉本机 OpenCV CGO_*，避免 TinyGo 0.44 标准库被污染。
set -euo pipefail
cd "$(dirname "$0")/.."

usage() {
	cat <<'EOF'
用法:
  ./scripts/flash.sh [固件路径]
  ./scripts/flash.sh --uart [串口设备] [--unlock] [固件路径]

示例:
  ./scripts/flash.sh                                         # SWD 烧录 akeman（默认）
  ./scripts/flash.sh ./firmware/app/arcade                   # SWD 烧录 arcade
  ./scripts/flash.sh ./firmware/examples/motor_lr            # SWD 烧录示例
  ./scripts/flash.sh --uart ./firmware/app/arcade            # 串口 /dev/ttyUSB0 烧录 arcade（需 BOOT0=1 + RESET）
  ./scripts/flash.sh --uart /dev/ttyUSB1 --unlock ./firmware/app/arcade  # 先解除写保护再串口烧录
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
		echo "ERROR: 未知参数: $1" >&2
		usage >&2
		exit 2
		;;
	*)
		if [[ -n "$TARGET" ]]; then
			echo "ERROR: 多余的参数: $1" >&2
			usage >&2
			exit 2
		fi
		TARGET="$1"
		shift
		;;
	esac
done

if [[ "$UNLOCK" -eq 1 && "$MODE" != "uart" ]]; then
	echo "ERROR: --unlock 仅支持 --uart 串口 Bootloader 模式（示例: ./scripts/flash.sh --uart --unlock ./firmware/app/arcade）" >&2
	exit 2
fi

TARGET="${TARGET:-./firmware/app/akeman}"
# 剥离尾部斜杠（如 Shell Tab 补全产生的 firmware/app/arcade/），防止静默回退 2KB 栈 target。
TARGET="${TARGET%/}"
TGT=bluepill
case "$TARGET" in
*firmware/app/*)
	TGT=./targets/bluepill-4k.json
	;;
esac

CLEAN=(env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH)

# 检查 TinyGo STM32F103 节拍定时器补丁（与 build.sh 对齐，防 TIM4 冲突）。
TINYGOROOT="$("${CLEAN[@]}" tinygo env TINYGOROOT)"
if ! grep -q 'initTickTimer(&machine.TIM1)' "$TINYGOROOT/src/runtime/runtime_stm32f103.go"; then
	echo "ERROR: TinyGo F103 节拍定时器补丁缺失（期望 initTickTimer(&machine.TIM1)），请先运行: sudo ./scripts/patch-tinygo-f103-tick.sh" >&2
	exit 1
fi

if [[ "$MODE" == "swd" ]]; then
	SWD_KHZ="${SWD_KHZ:-200}"
	if command -v openocd >/dev/null 2>&1; then
		ELF="$(mktemp /tmp/tinygo-flash-XXXXXX.elf)"
		trap 'rm -f "$ELF"' EXIT
		echo "== build ($TGT): $TARGET -> $ELF =="
		"${CLEAN[@]}" tinygo build -target="$TGT" -size short -o "$ELF" "$TARGET"
		echo "== openocd SWD (${SWD_KHZ} kHz): program & verify =="
		if ! openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
			-c "adapter speed ${SWD_KHZ}" \
			-c "program {$ELF} verify reset exit"; then
			echo "HINT: 若仍报 SWD 通信失败，请检查 SWDIO/SWCLK/GND 杜邦线接触，或尝试 SWD_KHZ=100 ./scripts/flash.sh $TARGET；亦可用 BOOT0=1 + --uart 串口烧录。" >&2
			exit 1
		fi
		echo "OK: SWD 烧录并校验完成（若刚才拨了 BOOT0=1，请拨回 0 再按 RESET 启动固件）。"
		exit 0
	fi
	exec "${CLEAN[@]}" tinygo flash -target="$TGT" "$TARGET"
fi

if ! command -v stm32flash >/dev/null 2>&1; then
	echo "ERROR: 未找到 stm32flash，请先安装（如 sudo apt install stm32flash）。" >&2
	exit 1
fi
if [[ ! -e "$UART_PORT" ]]; then
	echo "ERROR: 串口设备不存在: $UART_PORT" >&2
	exit 1
fi

BIN="$(mktemp /tmp/tinygo-flash-XXXXXX.bin)"
trap 'rm -f "$BIN"' EXIT

echo "== build ($TGT): $TARGET -> $BIN =="
"${CLEAN[@]}" tinygo build -target="$TGT" -size short -o "$BIN" "$TARGET"

if [[ "$UNLOCK" -eq 1 ]]; then
	echo "== stm32flash: write-unprotect $UART_PORT =="
	stm32flash -u "$UART_PORT"
	sleep 0.3
fi

echo "== stm32flash: write & verify ($UART_PORT) =="
if ! stm32flash -w "$BIN" -v -g 0x0 "$UART_PORT"; then
	echo "HINT: 请确认 BOOT0=1 后按过 RESET、无其他串口程序占用 $UART_PORT；若报写保护请加 --unlock 重试。" >&2
	exit 1
fi
echo "OK: 串口烧录并校验完成（掉电后正常启动请把 BOOT0 拨回 0 再按 RESET）。"
