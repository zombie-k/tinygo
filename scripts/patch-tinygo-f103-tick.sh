#!/usr/bin/env bash
# TinyGo STM32F103 默认用 TIM4 做 time.Sleep 节拍；本板电机 PWM 也占用 TIM4
#（PB8/PB9），Configure 后 Sleep 会快一个数量级甚至挂死。
# 本脚本把节拍改到空闲的 TIM1（编码器用 TIM2/TIM3，电机用 TIM4）。
set -euo pipefail

TG_ROOT="${TINYGO_ROOT:-$(tinygo env TINYGOROOT 2>/dev/null || true)}"
if [[ -z "${TG_ROOT}" ]]; then
  TG_ROOT="/usr/local/lib/tinygo"
fi
TARGET="${TG_ROOT}/src/runtime/runtime_stm32f103.go"
if [[ ! -f "${TARGET}" ]]; then
  echo "not found: ${TARGET}" >&2
  exit 1
fi

if grep -q 'initTickTimer(&machine.TIM1)' "${TARGET}"; then
  echo "already patched: ${TARGET} uses TIM1"
  exit 0
fi

if ! grep -q 'initTickTimer(&machine.TIM4)' "${TARGET}"; then
  echo "unexpected content in ${TARGET}; refuse to patch" >&2
  exit 1
fi

cp -a "${TARGET}" "${TARGET}.bak-tim4-tick"
sed -i 's/initTickTimer(&machine.TIM4)/initTickTimer(\&machine.TIM1)/' "${TARGET}"
echo "patched ${TARGET}: TIM4 → TIM1 (backup ${TARGET}.bak-tim4-tick)"
echo "rebuild firmware after this; no TinyGo reinstall needed."
