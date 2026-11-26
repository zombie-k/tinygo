# AGENTS.md

工作树：`tinygo.bak`，生产分支偏好 **`cursor/tinygo_refactor`**。

- 入口：`firmware/app/akeman`、`firmware/app/arcade`、`firmware/app/follow`、`firmware/app/tt`
- 已测勿毁：`firmware/driver/{ps2,oled,dwt}`（时序/DMA 行为）
- 包名：`driver`（单数）、`sonar`（非 ultrasonic）、`line`（非 tracking）；
  PS2 按键 API 为嵌入的 `ButtonState`：`Down` / `Pressed` / `Released`
- 协议：`pkg/protocol`；电机 TB6612
- 构建/烧录：`./scripts/build.sh`、`./scripts/flash.sh <path>`
- 文档真相：`docs/README.md`（canonical）；过程稿在 `docs/superpowers/`
- 旧代码：`legacy/`，禁止当权威实现
