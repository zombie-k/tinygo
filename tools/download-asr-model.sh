#!/usr/bin/env bash
# tools/download-asr-model.sh — 下载并执行固定 SHA-256 强校验的 SenseVoice-Small (int8) 本地 CPU ASR 模型。
#
# 用法：
#   ./tools/download-asr-model.sh                      # 下载并校验至 ~/.cache/tinygo-car/sense-voice
#   ./tools/download-asr-model.sh --verify-only [目录]  # 仅执行 SHA-256 校验
#   ./tools/download-asr-model.sh --force [目录]        # 强制重新下载并校验
set -euo pipefail

MODEL_NAME="sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17"
ARCHIVE_NAME="${MODEL_NAME}.tar.bz2"
MODEL_URL="${CAR_ASR_MODEL_URL:-https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/${ARCHIVE_NAME}}"
DEFAULT_DIR="${CAR_ASR_MODEL_DIR:-${HOME}/.cache/tinygo-car/sense-voice}"

# 官方 2024-07-17 SenseVoice-Small int8 模型文件固定 SHA-256 摘要
EXPECTED_MODEL_SHA256="${CAR_ASR_MODEL_SHA256:-c71f0ce00bec95b07744e116345e33d8cbbe08cef896382cf907bf4b51a2cd51}"
EXPECTED_TOKENS_SHA256="${CAR_ASR_TOKENS_SHA256:-f449eb28dc567533d7fa59be34e2abca8784f771850c78a47fb731a31429a1dc}"

FORCE=0
VERIFY_ONLY=0
TARGET_DIR=""
for arg in "$@"; do
  case "$arg" in
    --force|-f) FORCE=1 ;;
    --verify-only) VERIFY_ONLY=1 ;;
    -h|--help)
      echo "用法: $0 [--force|--verify-only] [目标目录（默认: ${DEFAULT_DIR}）]"
      exit 0
      ;;
    *)
      if [ -z "$TARGET_DIR" ]; then
        TARGET_DIR="$arg"
      else
        echo "错误：多余参数: $arg" >&2
        exit 2
      fi
      ;;
  esac
done
TARGET_DIR="${TARGET_DIR:-$DEFAULT_DIR}"

sha256_of() {
  if command -v sha256sum >/dev/null 2>&1; then
    sha256sum "$1" | awk '{print $1}'
  elif command -v shasum >/dev/null 2>&1; then
    shasum -a 256 "$1" | awk '{print $1}'
  else
    python3 -c 'import hashlib,sys; print(hashlib.sha256(open(sys.argv[1],"rb").read()).hexdigest())' "$1"
  fi
}

verify_dir() {
  local dir="$1"
  [ -f "${dir}/model.int8.onnx" ] && [ -f "${dir}/tokens.txt" ] || return 1
  local got_m got_t
  got_m="$(sha256_of "${dir}/model.int8.onnx")"
  got_t="$(sha256_of "${dir}/tokens.txt")"
  if [ "${got_m}" != "${EXPECTED_MODEL_SHA256}" ]; then
    echo "[SHA256 MISMATCH] model.int8.onnx: got ${got_m}, expected ${EXPECTED_MODEL_SHA256}" >&2
    return 1
  fi
  if [ "${got_t}" != "${EXPECTED_TOKENS_SHA256}" ]; then
    echo "[SHA256 MISMATCH] tokens.txt: got ${got_t}, expected ${EXPECTED_TOKENS_SHA256}" >&2
    return 1
  fi
  return 0
}

if [ "${VERIFY_ONLY}" -eq 1 ]; then
  if verify_dir "${TARGET_DIR}"; then
    echo "[OK] SHA-256 校验通过: ${TARGET_DIR}"
    exit 0
  fi
  exit 1
fi

if [ "${FORCE}" -eq 0 ] && verify_dir "${TARGET_DIR}"; then
  echo "[OK] SenseVoice-Small (int8) 已就绪且 SHA-256 校验通过: ${TARGET_DIR}"
  exit 0
fi

for cmd in tar bzip2; do
  if ! command -v "$cmd" >/dev/null 2>&1; then
    echo "错误：缺少命令 $cmd" >&2
    exit 1
  fi
done

TMP_DIR="$(mktemp -d)"
trap 'rm -rf "${TMP_DIR}"' EXIT
ARCHIVE_PATH="${TMP_DIR}/${ARCHIVE_NAME}"

echo "== 下载 SenseVoice-Small (int8) 模型 =="
echo "URL     : ${MODEL_URL}"
echo "目标目录: ${TARGET_DIR}"

if command -v curl >/dev/null 2>&1; then
  curl -fSL --retry 3 --retry-delay 2 -o "${ARCHIVE_PATH}" "${MODEL_URL}"
elif command -v wget >/dev/null 2>&1; then
  wget -O "${ARCHIVE_PATH}" "${MODEL_URL}"
else
  echo "错误：未找到 curl 或 wget" >&2
  exit 1
fi

tar -xjf "${ARCHIVE_PATH}" -C "${TMP_DIR}"
SRC_DIR="${TMP_DIR}/${MODEL_NAME}"
if ! verify_dir "${SRC_DIR}"; then
  echo "错误：下载的模型文件未通过 SHA-256 完整性校验，已拒绝安装" >&2
  exit 1
fi

mkdir -p "${TARGET_DIR}"
cp -f "${SRC_DIR}/model.int8.onnx" "${TARGET_DIR}/model.int8.onnx.tmp"
cp -f "${SRC_DIR}/tokens.txt" "${TARGET_DIR}/tokens.txt.tmp"
mv -f "${TARGET_DIR}/model.int8.onnx.tmp" "${TARGET_DIR}/model.int8.onnx"
mv -f "${TARGET_DIR}/tokens.txt.tmp" "${TARGET_DIR}/tokens.txt"

verify_dir "${TARGET_DIR}"
echo "[OK] SenseVoice-Small (int8) 安装与 SHA-256 校验通过: ${TARGET_DIR}"
