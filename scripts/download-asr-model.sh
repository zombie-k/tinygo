#!/usr/bin/env bash
# 一键下载并校验官方 SenseVoice-Small (int8) 本地 CPU ASR 模型（供 host/desktop/voice/asr.py 使用）。
# 用法：
#   ./scripts/download-asr-model.sh                     # 下载到 ~/.cache/tinygo-car/sense-voice
#   ./scripts/download-asr-model.sh /custom/model/dir   # 下载到指定目录
#   ./scripts/download-asr-model.sh --force             # 强制重新下载
set -euo pipefail

MODEL_NAME="sherpa-onnx-sense-voice-zh-en-ja-ko-yue-int8-2024-07-17"
ARCHIVE_NAME="${MODEL_NAME}.tar.bz2"
MODEL_URL="${CAR_ASR_MODEL_URL:-https://github.com/k2-fsa/sherpa-onnx/releases/download/asr-models/${ARCHIVE_NAME}}"
DEFAULT_DIR="${CAR_ASR_MODEL_DIR:-${HOME}/.cache/tinygo-car/sense-voice}"
MIN_MODEL_BYTES=10485760

FORCE=0
TARGET_DIR=""
for arg in "$@"; do
  case "$arg" in
    --force|-f) FORCE=1 ;;
    -h|--help)
      echo "用法: $0 [--force] [目标目录（默认: ${DEFAULT_DIR}）]"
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

check_ready() {
  local dir="$1"
  [ -f "$dir/model.int8.onnx" ] && [ -f "$dir/tokens.txt" ] || return 1
  local msize tsize
  msize="$(wc -c < "$dir/model.int8.onnx")"
  tsize="$(wc -c < "$dir/tokens.txt")"
  [ "$msize" -ge "$MIN_MODEL_BYTES" ] && [ "$tsize" -gt 0 ]
}

if [ "$FORCE" -eq 0 ] && check_ready "$TARGET_DIR"; then
  echo "[OK] SenseVoice-Small (int8) 模型已就绪: $TARGET_DIR"
  ls -lh "$TARGET_DIR/model.int8.onnx" "$TARGET_DIR/tokens.txt"
  exit 0
fi

for cmd in tar bzip2; do
  if ! command -v "$cmd" >/dev/null 2>&1; then
    echo "错误：缺少命令 $cmd，请先安装（例如 sudo apt install -y $cmd）" >&2
    exit 1
  fi
done

TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT
ARCHIVE_PATH="${TMP_DIR}/${ARCHIVE_NAME}"

echo "== 下载 SenseVoice-Small (int8) 模型 =="
echo "URL   : $MODEL_URL"
echo "目标目录: $TARGET_DIR"

if command -v curl >/dev/null 2>&1; then
  curl -fSL --retry 3 --retry-delay 2 -o "$ARCHIVE_PATH" "$MODEL_URL"
elif command -v wget >/dev/null 2>&1; then
  wget -O "$ARCHIVE_PATH" "$MODEL_URL"
else
  echo "错误：未找到 curl 或 wget，无法下载模型。" >&2
  exit 1
fi

echo "== 解压并校验文件 =="
tar -xjf "$ARCHIVE_PATH" -C "$TMP_DIR"
SRC_DIR="${TMP_DIR}/${MODEL_NAME}"
if [ ! -f "${SRC_DIR}/model.int8.onnx" ] || [ ! -f "${SRC_DIR}/tokens.txt" ]; then
  echo "错误：解压结果缺少 model.int8.onnx 或 tokens.txt" >&2
  exit 1
fi

mkdir -p "$TARGET_DIR"
cp -f "${SRC_DIR}/model.int8.onnx" "${TARGET_DIR}/model.int8.onnx.tmp"
cp -f "${SRC_DIR}/tokens.txt" "${TARGET_DIR}/tokens.txt.tmp"
mv -f "${TARGET_DIR}/model.int8.onnx.tmp" "${TARGET_DIR}/model.int8.onnx"
mv -f "${TARGET_DIR}/tokens.txt.tmp" "${TARGET_DIR}/tokens.txt"

if ! check_ready "$TARGET_DIR"; then
  echo "错误：模型校验失败（文件缺失或体积异常）" >&2
  exit 1
fi

echo "== 模型已就绪 =="
ls -lh "$TARGET_DIR/model.int8.onnx" "$TARGET_DIR/tokens.txt"
if command -v sha256sum >/dev/null 2>&1; then
  sha256sum "$TARGET_DIR/model.int8.onnx" "$TARGET_DIR/tokens.txt"
fi
echo "提示：运行 python3 host/desktop/voice_cli.py --demo --dry-run --mic 即可离线试麦。"
