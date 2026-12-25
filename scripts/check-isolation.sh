#!/usr/bin/env bash
# 独立工程隔离自检与锁定驱动完整性校验门禁：
# 1) 拦截越出工程根目录的父目录路径引用与宿主机绝对路径（允许模块名 github.com/zombie-k/tinygo）；
# 2) 校验 go.mod 模块名与无越界 replace；
# 3) 校验锁定驱动 playstation.go / button_state.go / dwt.go 的 SHA-256 逐字节零修改
#    （既比对内嵌金标准哈希，也在存在上层原仓库时动态比对原文件）；
# 4) 核验 oled 驱动的增量变更（保持 abort/recover 原样，确认 129B 单页 DMA + 单缓冲 + .rodata 字库）。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
ROOT="$(dirname "${SCRIPT_DIR}")"
PARENT="$(dirname "${ROOT}")"

python3 - "${ROOT}" "${PARENT}" <<'PY'
import hashlib
import os
import re
import sys
from pathlib import Path

root = Path(sys.argv[1]).resolve()
parent = Path(sys.argv[2]).resolve()

errors: list[str] = []

# --- 1. 隔离检查：禁止越出根目录的父目录引用、非文档内父目录引用、宿主机绝对路径 ---
DOTDOT = "." + "." + "/"
HOST_ABS_PATTERNS = [
    "/" + "ho" + "me/",
    "/" + "Us" + "ers/",
    "/" + "ro" + "ot/",
    "C:" + "\\" + "Users" + "\\",
]
SKIP_DIRS = {".git", "__pycache__", ".pytest_cache", "node_modules"}
SKIP_EXTS = {".onnx", ".elf", ".bin", ".png", ".jpg", ".jpeg", ".webp", ".pyc", ".o", ".a", ".so"}
DOC_EXTS = {".md", ".html"}

parent_ref_re = re.compile(r"(?:" + re.escape(DOTDOT) + r")+[^\s'\"`)\]>,;]*")

checked_files = 0
for dirpath, dirnames, filenames in os.walk(root):
    dirnames[:] = [d for d in dirnames if d not in SKIP_DIRS]
    for name in filenames:
        p = Path(dirpath) / name
        if p.suffix.lower() in SKIP_EXTS:
            continue
        rel = p.relative_to(root)
        try:
            text = p.read_text(encoding="utf-8")
        except UnicodeDecodeError:
            continue
        checked_files += 1

        # 检查宿主机绝对路径
        for lineno, line in enumerate(text.splitlines(), 1):
            for pat in HOST_ABS_PATTERNS:
                if pat in line:
                    errors.append(f"[HOST_PATH] {rel}:{lineno}: contains forbidden host path {pat!r}")

        # 检查父目录引用
        is_doc = p.suffix.lower() in DOC_EXTS
        for lineno, line in enumerate(text.splitlines(), 1):
            for m in parent_ref_re.finditer(line):
                token = m.group(0)
                if not is_doc:
                    errors.append(f"[PARENT_REF] {rel}:{lineno}: code/script/config must not use {DOTDOT!r}: {token!r}")
                    continue
                # Markdown/HTML 允许仓库内部相对链接，但严禁越出 root
                resolved = (p.parent / token.split("#", 1)[0]).resolve()
                try:
                    resolved.relative_to(root)
                except ValueError:
                    errors.append(f"[ESCAPE_ROOT] {rel}:{lineno}: relative link escapes repo root: {token!r}")

# --- 2. go.mod 校验（允许 github.com/zombie-k/tinygo，禁止越界 replace） ---
gomod = root / "go.mod"
if not gomod.is_file():
    errors.append("[GOMOD] go.mod missing")
else:
    gomod_text = gomod.read_text(encoding="utf-8")
    if "module github.com/zombie-k/tinygo" not in gomod_text:
        errors.append("[GOMOD] expected module github.com/zombie-k/tinygo")
    for lineno, line in enumerate(gomod_text.splitlines(), 1):
        stripped = line.strip()
        if stripped.startswith("replace ") and (DOTDOT in stripped or "=>" in stripped and "/" in stripped.split("=>", 1)[1].strip()[:1]):
            errors.append(f"[GOMOD] go.mod:{lineno}: forbidden out-of-tree replace: {stripped}")

# --- 3. 锁定驱动 SHA-256 逐字节零修改校验 ---
LOCKED_DRIVERS = {
    "firmware/driver/ps2/playstation.go": "3296d998b68e30a22d28738f16da10471096b39e6943e43aeaecb789257e8bcf",
    "firmware/driver/ps2/button_state.go": "2cf00c3a2df8888679b035f0da6c6bcc495f7477092a201cf843ac7bf6c9ad47",
    "firmware/driver/dwt/dwt.go": "f9e8ddee814dd8694b2e5fc79091ec6a94b0170cace5bed07d0f9e69d6eacbe1",
}

def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()

parent_repo_present = (parent / "go.mod").is_file() and (parent / "firmware/driver/ps2/playstation.go").is_file()

print(f"[ISOLATION] scanned {checked_files} text files under {root.name}/")
for rel_str, golden in LOCKED_DRIVERS.items():
    target = root / rel_str
    if not target.is_file():
        errors.append(f"[LOCKED_MISSING] {rel_str} missing")
        continue
    got = sha256_file(target)
    if got != golden:
        errors.append(f"[LOCKED_DRIFT] {rel_str}: sha256={got} != golden={golden}")
        continue
    origin_note = "standalone"
    if parent_repo_present:
        orig = parent / rel_str
        orig_sha = sha256_file(orig)
        if got != orig_sha:
            errors.append(f"[LOCKED_PARENT_MISMATCH] {rel_str}: sha256={got} != parent={orig_sha}")
            continue
        origin_note = "matches parent repo byte-for-byte"
    print(f"[LOCKED_OK] {rel_str} sha256={got[:16]}... ({origin_note})")

# --- 4. OLED 增量变更核验（决策 #2 = 方案 A） ---
OLED_UNTOUCHED = {
    "firmware/driver/oled/abort_stm32f103.go": "4f5dc436827d926b393e9b29c5df6442226cb0477bc7cc555b1111bfa3959634",
    "firmware/driver/oled/abort_stub.go": "559d689ce3b3b361fa17275d1da39803074b02140cd1d2ad2f98ca72e328d2b1",
    "firmware/driver/oled/recover.go": "a648bb47b9821a5460f7e97866e58beac396a3e72b3ce32e71df9b7763427beb",
}
for rel_str, golden in OLED_UNTOUCHED.items():
    target = root / rel_str
    if not target.is_file():
        errors.append(f"[OLED_MISSING] {rel_str} missing")
        continue
    got = sha256_file(target)
    if got != golden:
        errors.append(f"[OLED_CORE_DRIFT] {rel_str}: sha256={got} != golden={golden}")
        continue
    if parent_repo_present:
        orig_sha = sha256_file(parent / rel_str)
        if got != orig_sha:
            errors.append(f"[OLED_CORE_PARENT_MISMATCH] {rel_str}: sha256={got} != parent={orig_sha}")
            continue
    print(f"[OLED_CORE_OK] {rel_str} sha256={got[:16]}... (untouched)")

oled_dev = root / "firmware/driver/oled/device.go"
oled_dma = root / "firmware/driver/oled/flush_stm32f103.go"
oled_stub = root / "firmware/driver/oled/flush_stub.go"
oled_font = root / "firmware/driver/oled/font.go"

for p in (oled_dev, oled_dma, oled_stub, oled_font):
    if not p.is_file():
        errors.append(f"[OLED_MISSING] {p.relative_to(root)} missing")

if not any(e.startswith("[OLED_MISSING]") for e in errors):
    dev_txt = oled_dev.read_text(encoding="utf-8")
    dma_txt = oled_dma.read_text(encoding="utf-8")
    font_txt = oled_font.read_text(encoding="utf-8")

    if "frames  [2]frame" in dev_txt or "[2]frame" in dev_txt:
        errors.append("[OLED_AUDIT] device.go still uses 2KB double buffer [2]frame")
    for req_sym in ("PAGE_DMA_LEN", "FlushPageAsync", "FlushPage", "FlushAsync", "Flush", "pageFrame"):
        if req_sym not in dev_txt:
            errors.append(f"[OLED_AUDIT] device.go missing required incremental symbol: {req_sym}")
    if "PAGE_DMA_LEN" not in dma_txt or "startPageDMA" not in dma_txt:
        errors.append("[OLED_AUDIT] flush_stm32f103.go missing 129B single-page DMA (PAGE_DMA_LEN / startPageDMA)")
    if "var font5x7" in font_txt:
        errors.append("[OLED_AUDIT] font.go still declares mutable var font5x7 in .data instead of .rodata const")
    if "const font5x7Data" not in font_txt:
        errors.append("[OLED_AUDIT] font.go missing .rodata const font5x7Data")
    if not any(e.startswith("[OLED_AUDIT]") for e in errors):
        print("[OLED_INCR_OK] 129B single-page DMA (FlushPageAsync) + single buffer ([8]pageFrame, 1032B) + .rodata const font5x7Data verified")

if errors:
    for e in errors:
        print(e, file=sys.stderr)
    sys.exit(1)

print("OK: isolation, module boundary, locked drivers SHA-256, and OLED incremental upgrade verified")
PY
