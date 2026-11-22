# AGENTS.md — Agent 入口

仓库：`github.com/zombie-k/tinygo`。**先读根目录 `CLAUDE.md`**，它是本仓库的
系统提示词与硬性规则；本文只做索引。

## 切入点

- `firmware/akeman/` — AkeMan 完整车（Manual/Tracker/Auto/Link）
- `firmware/arcade/` — Arcade 简易车（Manual/Tracker/Link）

从入口沿真实 import 链追踪 `firmware/internal/*`、`pkg/protocol`、
`pkg/textfmt`。旧 `pkg/*`（除 protocol/textfmt）与 `sensor/*` 已整体归档到
`legacy/pkg`、`legacy/sensor`；`legacy/` 是历史/迁移期代码，生产禁止导入，
也不得当作权威实现。

## 文档

- 总索引与唯一真相：`docs/README.md`
- 需求/验收：`docs/requirements.md`（HR/IF/FR/NFR/AC/OI）
- 架构与现状：`docs/analysis.md`
- 实现/调参/排障：`docs/implementation.md`
- 协议：`docs/protocol.md`
- 硬件/引脚：`docs/hardware.md`
- 验证（当前未实车验证）：`docs/verification.md`

## Claude Code 结构

- 规则：`.claude/rules/stm32-firmware.md`
- 命令：`.claude/commands/build-cars.md`
- 技能：`.claude/skills/stm32-tinygo-car/SKILL.md`

## 输出期望

- 说明改了哪辆车、是否影响另一车。
- 给出构建/测试命令与 exit code；尺寸对照 Flash ≤63,000B、RAM ≤12,288B。
- 没有实车证据不得声称“已调好/已验证”。
