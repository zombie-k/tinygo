#!/usr/bin/env python3
"""协议单一真相源校验/生成工具（基于 pkg/protocol/schema.json）。

用法：
  python3 scripts/gen-protocol.py --check     # 校验 Go 与 Python 协议常量完全一致
  python3 scripts/gen-protocol.py --generate  # 由 schema.json 生成 pkg/protocol/commands_gen.go（可选）
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SCHEMA_PATH = ROOT / "pkg" / "protocol" / "schema.json"
GO_FRAME = ROOT / "pkg" / "protocol" / "frame.go"
GO_COMMANDS = ROOT / "pkg" / "protocol" / "commands.go"
PY_DESKTOP = ROOT / "host" / "desktop" / "protocol.py"
PY_GUI = ROOT / "host" / "gui" / "protocol.py"


def parse_go_consts(path: Path) -> dict[str, int]:
    out: dict[str, int] = {}
    pat = re.compile(r"^\s*([A-Z][A-Z0-9_]+)\s+(?:uint8\s+)?=\s+(0x[0-9A-Fa-f]+|\d+)")
    for line in path.read_text(encoding="utf-8").splitlines():
        m = pat.match(line)
        if m:
            out[m.group(1)] = int(m.group(2), 0)
    return out


def parse_py_consts(path: Path) -> dict[str, int]:
    out: dict[str, int] = {}
    pat = re.compile(r"^([A-Z][A-Z0-9_]+)\s*=\s*(0x[0-9A-Fa-f]+|\d+)\b")
    for line in path.read_text(encoding="utf-8").splitlines():
        m = pat.match(line)
        if m:
            out[m.group(1)] = int(m.group(2), 0)
    return out


def check_all(schema: dict) -> list[str]:
    errors: list[str] = []
    go_frame = parse_go_consts(GO_FRAME)
    go_cmds = parse_go_consts(GO_COMMANDS)
    py_desk = parse_py_consts(PY_DESKTOP)
    py_gui = parse_py_consts(PY_GUI)
    aliases = schema.get("python_desktop_aliases", {})

    # 1. Framing & Types -> frame.go + Python
    for group in ("framing", "types"):
        for k, want in schema[group].items():
            if go_frame.get(k) != want:
                errors.append(f"Go {GO_FRAME.name}: {k}={go_frame.get(k)} != {want}")
            py_k = "VER" if k == "VERSION" else k
            if py_k in ("SYNC0", "SYNC1", "HEADER_LEN", "CRC_POLY"):
                continue
            for name, py_map in (("desktop", py_desk), ("gui", py_gui)):
                if py_map.get(k, py_map.get(py_k)) != want:
                    errors.append(f"Py {name}: {py_k}={py_map.get(py_k)} != {want}")

    # 2. Devices & Results -> commands.go + Python
    for group in ("devices", "results"):
        for k, want in schema[group].items():
            if go_cmds.get(k) != want:
                errors.append(f"Go {GO_COMMANDS.name}: {k}={go_cmds.get(k)} != {want}")
            for name, py_map in (("desktop", py_desk), ("gui", py_gui)):
                if py_map.get(k) != want:
                    errors.append(f"Py {name}: {k}={py_map.get(k)} != {want}")

    # 3. Commands -> commands.go + Python (supporting desktop alias names)
    for _dev, cmap in schema["commands"].items():
        for k, want in cmap.items():
            if go_cmds.get(k) != want:
                errors.append(f"Go {GO_COMMANDS.name}: {k}={go_cmds.get(k)} != {want}")
            py_k = aliases.get(k, k)
            if py_desk.get(py_k) != want:
                errors.append(f"Py desktop: {py_k}={py_desk.get(py_k)} != {want}")
            # host/gui may use either canonical or desktop alias name
            gui_val = py_gui.get(k, py_gui.get(py_k))
            if gui_val != want:
                errors.append(f"Py gui: {k}/{py_k}={gui_val} != {want}")

    return errors


def main() -> int:
    parser = argparse.ArgumentParser(description="Check protocol constants against pkg/protocol/schema.json")
    parser.add_argument("--check", action="store_true", help="Verify Go and Python protocol definitions match schema")
    args = parser.parse_args()

    schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
    errors = check_all(schema)
    if errors:
        for e in errors:
            print(f"[MISMATCH] {e}", file=sys.stderr)
        return 1
    print("OK: Go (pkg/protocol) and Python (host/desktop, host/gui) match pkg/protocol/schema.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
