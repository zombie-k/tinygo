# CLAUDE.md — TinyGo STM32F103C8T6 双车工程

本仓库是 **TinyGo 嵌入式固件 + 少量上位机**，主产品为两辆 PCB V2 小车固件。

## 板卡与工具链

- MCU：STM32F103C8T6（Blue Pill）
- 构建：`tinygo build -target=bluepill ./app/stm32/<car>`
- 烧录：`tinygo flash -target=bluepill ./app/stm32/<car>`
- 串口：UART1 @ 115200；SWD 调试（`pkg/tool.DisableJTAG` 关闭 JTAG、保留 SWD）

## 正式入口（真相来源）

1. `app/stm32/akeman/car.go` — AkeMan：手动 / 循迹 / 自动避障 + MPU6050 + 编码器  
2. `app/stm32/arcade/car.go` — Arcade：手动 / 循迹为主  

分析与改动时 **从上述入口向下追踪** `pkg/`、`sensor/` 依赖。不要把 `test/`、`terminal/`、`xiangqian5/`、根目录 `stm32/` 当作主架构。

## 目录地图

| 路径 | 说明 |
|------|------|
| `app/stm32/*` | 正式固件入口 |
| `pkg/board` | PCB V2 引脚（`Akeman` / `Arcade`） |
| `pkg/servoctrl` | PCA9685 舵机脉宽/角度 |
| `pkg/ioctrl` | UART 二进制协议 |
| `pkg/remote` | PS2 手柄（正式用这个，勿用 `pkg/playstation`） |
| `pkg/display` | OLED 阻塞驱动（正式两车当前用这个） |
| `pkg/oleddma` | OLED DMA+双缓冲（配合 `pkg/i2cbus`：CPU 与刷屏重叠，舵机/MPU 串行短等） |
| `pkg/i2cbus` | I2C1 总线锁（OLED DMA / PCA9685 / MPU） |
| `pkg/device` | SensorHub |
| `pkg/encoder` / `pkg/pid` / `pkg/dwt` / `pkg/tool` | 测速 / PID / DWT / JTAG |
| `sensor/motor` | L298N 风格双电机 |
| `sensor/ultrasonic` / `tracking` / `mpu6050` | 传感器 |
| `test/` `terminal/` `xiangqian5/` `stm32/` | 实验或历史代码 |
| `host/` | 上位机 |

## 编码约定

- 共享且两车行为一致 → 放 `pkg/` 或 `sensor/`；车特异逻辑留在各自 `car.go`。
- **禁止**为抽象而合并两车的 `UpdateCarState`（算法不同：AkeMan 差速+舵机，Arcade 多为 `SetArcadeDrive`）。
- 不删除实验目录；不确定的旧文件先标注/移动到 `_bak`，勿静默删除。
- 少引入第三方依赖；TinyGo 兼容性优先。
- 改固件后必须：`tinygo build -target=bluepill` 验证对应入口。

## 禁止事项

- 不要把 `xiangqian5` 或 `test` 里的重复驱动当作“权威实现”去覆盖 `pkg/`/`sensor/`。
- 不要在未核对引脚表的情况下改 `tracking5`（AkeMan=PC1，Arcade=PC14）。
- 不要提交大体积二进制到 git（`.elf` / 本机 `cmd`/`uart` 可执行文件若本就存在则勿再扩大）。

## 与 Superpowers 协作

复杂改动遵循：`brainstorming` → `writing-plans` → 小步实现 → `verification-before-completion`。  
本机技能缓存：`~/.claude/plugins/cache/claude-plugins-official/superpowers/6.3.0/skills/`。  
详细文档：仓库 `docs/stm32-project/`；Project 交付副本见 Context Store `docs/stm32-cars/`。

## 常用命令

```bash
tinygo build -target=bluepill -o /tmp/akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -o /tmp/arcade.elf ./app/stm32/arcade
tinygo flash -target=bluepill ./app/stm32/akeman
```
