#!/usr/bin/env bash
# 公共 TinyGo 环境与 STM32F103 固件预算门禁辅助库（由 build.sh / flash.sh source 使用）。

# 清理宿主机交叉编译/CGO 污染变量，避免 TinyGo 调用 arm-none-eabi 工具链时混入宿主机头文件。
TINYGO_CLEAN=(env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH -u CPATH -u C_INCLUDE_PATH)

# 固件硬红线预算（STM32F103C8T6：64KB Flash / 20KB SRAM）
DEFAULT_MAX_FLASH_BYTES=63000
DEFAULT_MAX_RAM_BYTES=12288

tinygo_root() {
	if [[ -n "${TINYGOROOT:-}" ]]; then
		printf '%s\n' "${TINYGOROOT}"
		return 0
	fi
	if [[ -n "${TINYGO_ROOT:-}" ]]; then
		printf '%s\n' "${TINYGO_ROOT}"
		return 0
	fi
	"${TINYGO_CLEAN[@]}" tinygo env TINYGOROOT
}

# 校验 TinyGo STM32F103 节拍定时器补丁（TIM4 -> TIM1），防止电机 PWM 覆盖系统 Sleep 节拍。
check_f103_tim1_tick_patch() {
	local tg_root target
	tg_root="$(tinygo_root)"
	target="${tg_root}/src/runtime/runtime_stm32f103.go"
	if [[ ! -f "${target}" ]]; then
		echo "ERROR: TinyGo F103 runtime not found: ${target}" >&2
		return 1
	fi
	if ! grep -q 'initTickTimer(&machine.TIM1)' "${target}"; then
		echo "ERROR: TinyGo F103 tick patch missing (expected initTickTimer(&machine.TIM1))." >&2
		echo "Run: sudo ./scripts/patch-tinygo-f103-tick.sh" >&2
		return 1
	fi
}

# 使用 arm-none-eabi-size（回退 size）校验 ELF 体积是否满足 Flash/RAM 红线。
# 用法：check_elf_budget <elf_path> [max_flash_bytes] [max_ram_bytes]
check_elf_budget() {
	local elf="$1"
	local max_flash="${2:-${DEFAULT_MAX_FLASH_BYTES}}"
	local max_ram="${3:-${DEFAULT_MAX_RAM_BYTES}}"
	local size_tool=""

	if [[ ! -f "${elf}" ]]; then
		echo "ERROR: ELF not found: ${elf}" >&2
		return 1
	fi
	if command -v arm-none-eabi-size >/dev/null 2>&1; then
		size_tool="arm-none-eabi-size"
	elif command -v size >/dev/null 2>&1; then
		size_tool="size"
	else
		echo "ERROR: neither arm-none-eabi-size nor size found in PATH" >&2
		return 1
	fi

	local line text data bss flash ram
	line="$("${size_tool}" "${elf}" | awk 'NR==2 {print $1, $2, $3}')"
	read -r text data bss <<<"${line}"
	flash=$((text + data))
	ram=$((data + bss))

	printf '[BUDGET] %s: text=%d data=%d bss=%d | flash=%d/%d B (free %d B) | static_ram=%d/%d B (free %d B)\n' \
		"$(basename "${elf}")" "${text}" "${data}" "${bss}" \
		"${flash}" "${max_flash}" "$((max_flash - flash))" \
		"${ram}" "${max_ram}" "$((max_ram - ram))"

	if (( flash > max_flash )); then
		echo "ERROR: Flash budget exceeded for ${elf}: ${flash} > ${max_flash}" >&2
		return 1
	fi
	if (( ram > max_ram )); then
		echo "ERROR: Static RAM budget exceeded for ${elf}: ${ram} > ${max_ram}" >&2
		return 1
	fi
}
