# Design: STM32 双车固件共享层抽取

**Date:** 2026-11-20  
**Status:** Approved by assignment (full delivery: analyze → plan → refactor → prompts)  
**Classification:** Architectural (bounded extraction)

## Intent

以 `app/stm32/akeman` 与 `app/stm32/arcade` 为正式固件真相来源，提取**行为一致**的重复代码，保留各车差异化驾驶/避障逻辑，并留下可复用的 Claude Code 项目指令。

## Approaches considered

1. **单一 `carlib` 大包** — 把模式状态机也塞进库 → 过重，否决  
2. **仅文档不改代码** — 不满足重构目标 → 否决  
3. **薄共享：`pkg/board` + `pkg/servoctrl`（推荐）** — 引脚表 + PCA9685 脉宽换算；入口保留算法 → **采用**

## Design

### `pkg/board`

- 定义 PCB V2 公共引脚与两车差异字段（`Tracking5`、I2C 建议频率注释）
- 不持有运行时状态

### `pkg/servoctrl`

- 常量：`Min/Mid/MaxPulseNs`、`TurnMin/Max`、`PeriodNs/Us`、通道号
- `Controller` 包装 `pca9685.Dev`：`SetPulse`、`SetAngle`、`SetFromStick`

### 入口变更

- 删除本地重复舵机函数与重复常量；引脚可继续用本地别名绑定到 `board.Akeman` / `board.Arcade`
- `UpdateCarState` / 避障 / 模式处理留在各 `car.go`

### Docs / prompts

- Project Store：`docs/stm32-cars/*`
- Repo：`CLAUDE.md`、`AGENTS.md`、`.claude/rules/`、`docs/stm32-project/`
