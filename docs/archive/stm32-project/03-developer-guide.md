# 重构后开发指南 — TinyGo STM32 双车

## 工具链

- 板卡：STM32F103C8T6（Blue Pill）
- TinyGo：本机验证为 `0.39.0`（`tinygo version`）
- 目标：`-target=bluepill`
- 模块：`github.com/zombie-k/tinygo`

## 编译与烧录

在仓库根目录：

```bash
# AkeMan（完整功能：手动/循迹/自动避障 + MPU + 编码器）
tinygo build -target=bluepill -o akeman.elf ./app/stm32/akeman
tinygo flash -target=bluepill ./app/stm32/akeman

# Arcade（手动/循迹为主）
tinygo build -target=bluepill -o arcade.elf ./app/stm32/arcade
tinygo flash -target=bluepill ./app/stm32/arcade
```

串口调试：UART1 115200。烧录通常走 SWD（已 `DisableJTAG`，保留 SWD）。

可选尺寸优化：`tinygo build -target=bluepill -opt=z -o out.elf ./app/stm32/akeman`

## 目录约定

| 路径 | 用途 |
|------|------|
| `app/stm32/akeman/` | **正式** AkeMan 固件入口 |
| `app/stm32/arcade/` | **正式** Arcade 固件入口 |
| `pkg/board/` | PCB V2 引脚表 |
| `pkg/servoctrl/` | PCA9685 舵机脉宽/角度 |
| `pkg/*`、`sensor/*` | 正式共享库/驱动 |
| `test/`、`terminal/`、`xiangqian5/`、`stm32/` | 实验/历史，非主架构 |
| `host/` | 上位机（非固件） |
| `CLAUDE.md` / `AGENTS.md` / `.claude/` | AI 助手项目指令 |

## 两车差异速查

| 项 | AkeMan | Arcade |
|----|--------|--------|
| 引脚表 | `board.Akeman` | `board.Arcade` |
| tracking5 | PC1 | PC14 |
| MPU6050 | 有 | 无 |
| 编码器 | 有 | 无 |
| ModeAuto 避障 | 有 | 无 |
| 默认模式 | Manual（运行时切） | Tracker |
| 电机混合 | `SetSpeed` 差速 + 转向舵机 | `SetArcadeDrive`（舵机计算保留未启用） |
| 遥测 UART | 构造包，写串口注释掉 | 写出 `Serialize()` |

## 如何加功能

1. **只改一辆车的行为**：改对应 `app/stm32/<car>/car.go`，不要强行抽到共享包。  
2. **两车都要的引脚/舵机**：改 `pkg/board` 或 `pkg/servoctrl`，再改两入口。  
3. **新传感器驱动**：放 `sensor/<name>/`，由入口 `Register`/`New`。  
4. **协议命令**：扩展 `pkg/ioctrl`，在入口 `uartReceiverTask` 增加 case。  
5. **实验验证**：可先在 `test/<topic>/` 写独立 `main`，确认后再并入正式入口。

## 编码约定

- 入口保持 `package main`；共享逻辑进 `pkg/` 或 `sensor/`。
- 不统一两车 `UpdateCarState`（语义不同）。
- 嵌入式避免堆分配热路径；慎用新依赖。
- 改完至少对改动的入口执行 `tinygo build -target=bluepill`。

## 常用手柄映射（现行）

- L1 Manual / L2 Tracker /（AkeMan）SQUARE Auto  
- START：ready（AkeMan 切换；Arcade 置 true）  
- TRIANGLE/CROSS：level ±10；R1/R2：level=0  
