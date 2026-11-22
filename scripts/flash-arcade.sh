#!/usr/bin/env bash
# 烧录 Arcade（SWD；一次只接一辆车）。
set -euo pipefail

cd "$(dirname "$0")/.."

tinygo flash -target=bluepill ./firmware/arcade
