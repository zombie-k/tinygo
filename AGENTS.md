# AGENTS.md

工作树：`tinygo.bak`，生产分支偏好 **`cursor/tinygo_refactor`**。

- 入口：`firmware/akeman`、`firmware/arcade`
- 已测勿毁：`firmware/internal/drivers/{ps2,oleddma,dwt}`
- 协议：`pkg/protocol`；电机 TB6612
- 构建/烧录：`./scripts/build.sh`、`./scripts/flash.sh <path>`
- 旧代码：`legacy/`
