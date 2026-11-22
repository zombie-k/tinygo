# TinyGo STM32F103C8T6 双车固件 — 架构与代码分析

> 分析基准：仓库 `/home/kekys/github/tinygo`，入口 `app/stm32/{akeman,arcade}/car.go`  
> 板卡：STM32F103C8T6（Blue Pill）+ PCB V2  
> 工具链：TinyGo 0.39.0 / Go 1.25.1 / 模块 `github.com/zombie-k/tinygo`

## 1. 正式固件 vs 实验路径（盘点）

| 类别 | 路径 | 角色 |
|------|------|------|
| **正式固件入口** | `app/stm32/akeman/car.go` | AkeMan 车：手动/循迹/自动避障 + MPU + 编码器 |
| **正式固件入口** | `app/stm32/arcade/car.go` | Arcade 车：手动/循迹为主，默认 ModeTracker |
| **共享库（正式依赖）** | `pkg/*`、`sensor/*` | 驱动、协议、显示、电机、传感器 |
| **历史/备用固件** | `stm32/stm32_ioctrl.go`、`stm32_ioctrlv2.go` | 早期一体式固件，非当前双车入口 |
| **实验/诊断** | `stm32/diag/`、`stm32/dwt_stm32/`、`stm32/tim/` | 板级探针 |
| **传感器/外设单测** | `test/**` | OLED、PS2、超声波、MPU、循迹、协议等 |
| **终端/Wokwi 类** | `terminal/**` | LED/电机/舵机试验 |
| **旧项目切片** | `xiangqian5/**` | 另一套 motor/ps2/car，勿与正式入口混淆 |
| **上位机** | `host/**` | Linux 侧 UART/手柄/协议，非固件 |
| **备份** | `app/stm32/akeman/car.go.bak*` | 历史快照（重构后移入 `_bak/`） |

**原则**：架构与重构以两入口为真相来源；`test/`、`terminal/`、`xiangqian5/`、`stm32/*.go` 仅盘点，不并入主架构。

## 2. 两入口调用链

### 2.1 共同启动骨架

```
init()
  └─ tool.DisableJTAG()          # 释放 PA15/PB3/PB4 给循迹
  └─ UART1 115200 + LED

main()
  ├─ 启动指示（LED 闪烁 + UART boot 日志）
  ├─ dwt.Enable()                # 微秒级延时（PS2/超声波）
  ├─ go uartReceiverTask()       # ioctrl 协议：上位机设舵机角
  ├─ I2C1 (PB6/PB7)              # OLED + PCA9685（akeman 另挂 MPU6050）
  ├─ remote.NewPlayStation(...)  # PS2：PA5/PA4/PA3/PA2
  ├─ pca9685 @ 0x40              # 转向舵机 ch0 + 超声波舵机 ch1
  ├─ display.NewOLED @ 0x3C
  ├─ motor.NewL298N(TIM4, PB8/PB9, 方向脚…)
  ├─ ultrasonic.Register(PB10/PB11)
  ├─ device.SensorHub + 红外（可选）
  ├─ tracking.NewTracker(5 路)
  ├─ InitJoyStack(ps2)
  └─ select 多 ticker 主循环
```

### 2.2 AkeMan（功能完整车）

额外链路：

- `mpu6050.New(I2C1)` → 校准 → `mpuTicker` 更新偏航
- `encoder.NewHardwareEncoder` 左右轮测速（TIM3/TIM2 相关通道）
- ticker：Telemetry 100ms / Avoid 50ms / PS2 50ms / Tracker 10ms / MPU 100ms
- 模式：`ModeManual` / `ModeTracker` / `ModeAuto` / `ModeConfig`
  - Manual：摇杆油门/转向 + 红外限速 + 超声波舵机摇杆
  - Tracker：5 路循迹误差 → PID → `UpdateCarState`
  - Auto：超声波距离 + 红外掩码 → **非阻塞避障状态机**（扫描 4 方向 / 选向 / 弧线或坦克转向 / 可选 MPU 偏航结束）
- `UpdateCarState`：转向舵机脉宽 + **差速 SetSpeed**（与 Arcade 算法不同）
- 遥测包构造后默认不写 UART（`uart.Write` 注释掉）

### 2.3 Arcade（循迹/手动简化车）

- 无 MPU、无编码器、无 Auto 避障状态机
- 默认 `operateMode = ModeTracker`
- IR 注册被注释；遥测包 **会** `uart.Write(pkt.Serialize())`
- I2C 400 kHz；tracking5 = `PC14`（AkeMan 为 `PC1`）
- `UpdateCarState`：转向舵机计算后 **未启用** `SetPhased`，电机用 `SetArcadeDrive`
- PS2 START 置 ready、SELECT 取消；AkeMan 用 START 切换 ready，L1/L2/SQUARE 切模式

## 3. 模块图（正式依赖）

```
app/stm32/{akeman|arcade}/car.go
├── pkg/tool          DisableJTAG, Itoa
├── pkg/dwt           周期计数延时
├── pkg/remote        PS2 手柄
├── pkg/display       OLED（I2C SSD1306 封装）
├── pkg/device        SensorHub（数字传感器掩码 + 测距字段）
├── pkg/ioctrl        UART 二进制协议（解析/遥测包）
├── pkg/pid           循迹 PID
├── pkg/encoder       [仅 akeman] 硬件编码器
├── sensor/motor      L298N/TB6612 风格 PWM+方向
├── sensor/ultrasonic HC-SR04
├── sensor/tracking   5 路循迹
├── sensor/mpu6050    [仅 akeman]
└── tinygo.org/x/drivers/pca9685
```

硬件抽象层次：

1. **板脚/定时器**：`machine` + `tool.DisableJTAG`
2. **外设驱动**：`sensor/*`、`pkg/remote`、`pkg/display`、`pca9685`
3. **融合/协议**：`pkg/device`、`pkg/ioctrl`、`pkg/pid`
4. **应用状态机**：入口 `car.go` 内（模式、避障、UI）

## 4. 重复与风险点

| 问题 | 说明 | 风险 |
|------|------|------|
| 双入口复制粘贴 | 舵机脉宽/角度、UART 收包、InitJoyStack、引脚常量大量重复 | 修一处漏一处 |
| 驱动算法不一致 | AkeMan `SetSpeed` 差速 vs Arcade `SetArcadeDrive`；同名 `UpdateCarState` 语义不同 | 误改另一车行为 |
| 命名误导 | 日志写 “TB6612FNG Loaded” 但代码用 `motor.L298N` | 维护误解 |
| OLED 重复实现 | `pkg/display`、`sensor/display`、`pkg/oled-display`、`test/oled*` | 选错包 |
| PS2 重复 | `pkg/remote` vs `pkg/playstation` vs `xiangqian5/ps2` | 正式应用应只走 `pkg/remote` |
| 备份文件在入口旁 | `car.go.bak*` 可能被误编译/误读 | 已计划移入 `_bak/` |
| TinyGo 并发 | `go uartReceiverTask` + 主循环写舵机/电机 | 嵌入式竞态需知悉 |
| Auto 避障复杂度 | 状态机与预触发超声波耦合在单一文件 ~766 行 | 后续可拆文件但勿过早抽象 |

## 5. 协议与通信摘要

- 帧：`0x55` + magic + DevType + Cmd + 16B payload + XOR + `0xED`（见 `pkg/ioctrl/defs.go`）
- 固件侧：`uartReceiverTask` 当前主要处理 `DevServo` / `ServoCmdSetAngle`
- 遥测：`ioctrl.NewTelemetryPacket(hub.Snapshot())` — Arcade 发出，AkeMan 暂存未发

## 6. 结论（给重构的约束）

1. 两车是 **同 PCB 家族、不同功能切片**，共享外设初始化与舵机/协议辅助，不共享驱动混合算法与避障状态机。
2. 正式依赖收敛到 `pkg/` + `sensor/`；实验目录只标注。
3. 提取真正重复且行为一致的代码（舵机脉宽换算、板级引脚表、可选 UART 舵机处理）；保留各车 `UpdateCarState` 与模式逻辑在入口侧。
