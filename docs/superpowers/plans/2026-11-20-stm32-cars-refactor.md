# 双车固件重构计划

> **For agentic workers:** 按任务勾选执行；每步后 `tinygo build` 验证对应入口。  
> **Goal:** 消除双入口中真实重复的舵机/板脚/协议辅助，厘清正式 vs 实验目录，不改变两车既有驾驶语义。  
> **Architecture:** 新增薄共享库 `pkg/board`（PCB V2 引脚）与 `pkg/servoctrl`（PCA9685 脉宽/角度）；入口仍为各自 `package main`。  
> **Tech Stack:** TinyGo + STM32F103C8T6（`-target=bluepill`）  
> **Spec:** 见同目录 `01-architecture-analysis.md` 与仓库 `docs/superpowers/specs/2026-11-20-stm32-cars-refactor-design.md`

## Global Constraints

- 板卡：STM32F103C8T6 / Blue Pill / TinyGo target `bluepill`
- 不删除 `test/`、`terminal/`、`xiangqian5/`、`stm32/` 实验代码；可加 README 标注
- 不统一 AkeMan 与 Arcade 的 `UpdateCarState` 算法（语义不同）
- 嵌入式慎引新依赖；只加本仓库内包
- 备份文件移出编译视线，不删除内容

---

### Task 1: 共享板脚与舵机辅助库

**Files:**
- Create: `pkg/board/pcbv2.go`
- Create: `pkg/servoctrl/servo.go`
- Modify: `app/stm32/akeman/car.go`、`app/stm32/arcade/car.go`（改用共享库）
- Move: `app/stm32/akeman/car.go.bak*` → `app/stm32/akeman/_bak/`

**Produces:**
- `board.Pins` / `board.Akeman` / `board.Arcade` 引脚表
- `servoctrl.Controller`：`SetPulse` / `SetAngle` / `StickToChannel` / 脉宽常量

- [ ] Step 1: 实现 `pkg/board`、`pkg/servoctrl`
- [ ] Step 2: 两入口改为使用共享库；删除重复本地常量/函数
- [ ] Step 3: `tinygo build -target=bluepill -o /tmp/akeman.elf ./app/stm32/akeman` 与 arcade
- [ ] Step 4: 移动 bak 文件；入口目录加简短 README

### Task 2: 目录约定与实验标注

**Files:**
- Create: `app/stm32/README.md`
- Create: `test/README.md`、`terminal/README.md`、`xiangqian5/README.md`、`stm32/README.md`（简短“实验/历史”说明）
- Create: 仓库 `docs/stm32-project/*` 镜像关键用户文档链接

### Task 3: Claude Code / Cursor 系统提示词

**Files:**
- Create: `CLAUDE.md`、`AGENTS.md`
- Create: `.claude/rules/stm32-firmware.md`、`.claude/commands/build-cars.md`

### Task 4: Verification

- [ ] 两入口 tinygo build 成功
- [ ] 文档路径与计划一致
- [ ] git commit（本机分支，按惯例可 push）

## 风险与回滚

| 风险 | 缓解 | 回滚 |
|------|------|------|
| 共享库改坏舵机脉宽 | 常量数值与原入口逐字对齐；build 后对比 diff | `git checkout` 入口文件 |
| 引脚表写错一车 | Akeman/Arcade 分字段（尤其 tracking5） | 恢复本地 pin 变量 |
| 过度抽象 | 刻意不抽 UpdateCarState / 避障状态机 | N/A |

## 明确不做（YAGNI）

- 不合并两车为单一二进制
- 不删除或迁移 `xiangqian5`/`test` 源码
- 不引入 RTOS / 新第三方驱动
- 不在本次统一日志字符串 “TB6612” 以外的大范围文案清洗（可顺手在 README 注明）
