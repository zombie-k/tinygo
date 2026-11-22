# STM32 双车项目文档（历史归档）

> **历史 / 已归档，不再维护。**
> 本目录是 2026-11-22 分层重写前 `docs/stm32-project/` 的冻结快照，入口路径（如 `app/stm32/*`）、22 字节 `pkg/ioctrl` 协议、OLED DMA 方案、5 ticker 调度等均已过时。
> **当前唯一真相**：根目录 [`docs/README.md`](../../README.md) 索引的 canonical 文档：`docs/analysis.md`、`docs/requirements.md`、`docs/implementation.md`、`docs/protocol.md`、`docs/hardware.md`、`docs/verification.md`（均已创建）。
> 设计与计划过程见 [`docs/superpowers/`](../../superpowers/)。保留本目录仅供追溯，**不得按本文档修改当前代码**。

完整交付优先在 Project Context Store `docs/stm32-cars/`。本目录为仓库镜像：

| 文档 | 内容 |
|------|------|
| 01-architecture-analysis.md | 架构与调用链 |
| 02-refactor-plan.md | 重构计划 |
| 03-developer-guide.md | 编译/目录/加功能 |
| 04-line-by-line-review.md | 逐行级实现审查 |
| 05-implementation-notes.md | 实现说明（注释级） |
| 06-requirements-from-code.md | 从代码反推的需求规格 |
| 07-oled-dma-design.md | OLED DMA+双缓冲方案 |
| 08-oled-i2c-byte-protocol.md | SSD1306 I2C 字节与 DMA 原理 |
| 09-akeman-feature-inventory.md | AkeMan 功能清单（重写基线） |
| 10-akeman-rewrite-design.md | AkeMan 全量重写设计 |

AI 指令：根目录 `CLAUDE.md`、`AGENTS.md`、`.claude/`  
Superpowers：`docs/superpowers/`
