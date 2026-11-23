# CLAUDE.md — TinyGo 双车（refactor）

- 入口：`firmware/akeman`、`firmware/arcade`
- 已测驱动勿乱改协议时序：`firmware/internal/drivers/ps2`、`oleddma`、`dwt`
- 协议：`pkg/protocol`（AA 55 … CRC ED）；遥测见 `telemetry.go`
- 电机：TB6612，`firmware/internal/drivers/motor`
- 构建：`./scripts/build.sh`；烧录：`./scripts/flash.sh ./firmware/akeman`
- 旧代码在 `legacy/`，禁止当权威实现
