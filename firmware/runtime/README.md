# `firmware/runtime/` — STM32 单协程 10ms 实时运行时

## 1. 职责边界

- **负责**：驱动双车 STM32F103 固件的完整上电引导与 100 Hz 单协程主循环，统筹传感器采样、USART1 非阻塞中断 RX/DMA1_Ch4 TX 环、Protocol v2 命令批处理、控制步进、执行器统一写盘、24B 遥测上报、I2C1 防饥饿 129B 单页 OLED 刷新、PS2 单状态机退避恢复与 2500ms IWDG 喂狗。
- **不负责**：车辆控制算法数学逻辑（归 [firmware/control](../control/README.md)）与双车具体标定值（归 [firmware/app](../app/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `app.go` | 静态 `App` 容器、`AppSpec`、`EarlyInit`、`BootSequence`、`CalibrateMPU`、`TickGrid`（DWT 32 位毫秒时钟）与 `App.Run` 6 步正序主循环 |
| `peripherals.go` | 值嵌入外设聚合 `Peripherals`、周期传感器采样（PS2/IR/Sonar/Encoder/MPU）、预控制动作落地与统一执行器输出 |
| `uart_ring.go` | 128B 纯 Go 零分配发送环形缓冲 `UARTTxRing`（主机可单测，原子帧入环、零残帧） |
| `uart_stm32.go` / `uart_stub.go` | STM32 USART1 中断 RX 环直抽 + `DMA1_Channel4` 完成中断非阻塞发送（主循环 <20 µs）及主机桩 |
| `i2c_stm32.go` | STM32 I2C1 400 kHz 初始化与 9 时钟总线挂死硬件恢复注册 |
| `ps2_runner.go` | 统一 PS2 单状态机（`ps2Offline <-> ps2Online`）、50ms 快读与离线指数退避重连（重配前后主动喂狗） |
| `sonar_filter.go` | 超声 3 点中值滤波、有效时间窗与声呐舵机转动跨角静音屏蔽窗 |
| `telemetry.go` | `BuildTelemetry` 与 `SendTelemetry`：组装 24B Protocol v2 遥测（含独立 `SteerDeg`/`UptimeMs16`/`OdomDelta`） |
| `oled_ui.go` | 低 RAM 仪表盘渲染（基于 `pkg/textfmt` 零堆分配）与 129B 单页 DMA 步进调度 |
| `runtime_test.go` | `UARTTxRing` 环形回绕与 `SonarFilter` 中值/静音窗主机单测（3 组 `Test*`） |

## 3. 10ms 实时拍表与外设节拍

| 周期 | 拍号条件 | 执行任务 | 典型耗时 |
| :---: | :--- | :--- | :---: |
| `10 ms` | 每拍 | `DrainUART1RX` → `comm` 批处理 → `control.UpdateWithCaps` → 执行器输出 → IWDG 喂狗 | `< 1.2 ms` |
| `20 ms` | `tick % 2 == 0` | MPU6050 2B 突发读（~0.1 ms）→ 执行器更新 → 紧接发起 1 页 129B OLED DMA（2.90 ms 后台） | 后台零阻塞 |
| `50 ms` | `tick % 5 == 0` | PS2 非阻塞快读、前向 IR 采样、TIM2/3 编码器读数与速度闭环/斜坡更新 | `< 0.5 ms` |
| `60 ms` | `tick % 6 == 0` | HC-SR04 12 µs 触发脉冲（Echo 由 EXTI+DWT 异步完成） | `~15 µs` |
| `100 ms` | `nowMs - last >= 100` | 24B Protocol v2 遥测入 DMA TX 环（10 Hz） | `< 20 µs` |
| `250 ms` | `nowMs - last >= 250` | OLED 帧缓冲重绘（8 页共 160 ms 完整刷屏，6.25 FPS 无撕裂） | `< 0.6 ms` |

## 4. 单协程 6 步正序流水线

```mermaid
flowchart LR
  S1["1. ReadInputs (传感器采样)"] --> S2["2. DrainUART1RX + comm 路由 + PreControlAction"]
  S2 --> S3["3. control.UpdateWithCaps (100Hz)"]
  S3 --> S4["4. ApplyDrive (TB6612 + PCA9685 统一单写)"]
  S4 --> S5["5. Telemetry入环 + 20ms单页OLED DMA + PS2恢复"]
  S5 --> S6["6. FeedWatchdog(2500ms) + LED心跳"]
```

## 5. 对外接口与关键不变量

- **单协程零第 2 栈**：`App` 静态分配在 BSS，主循环内完成全部收发与调度，`App.Run` 实测栈帧仅 `816 B`（AkeMan）/ `800 B`（Arcade）。
- **单拍零双写**：预控制动作先于 `control.UpdateWithCaps`，最终由 `ApplyDrive` 统一写盘，消除同拍舵机双写与 `ResetYaw` 延迟一拍问题。
- **中断优先级序**：`IRQ_USART1 (0xc0)` > `TIM1 Tick (0xc1)` > `IRQ_DMA1_Channel4 UART1_TX (0xc8)` > `OLED DMA1_Ch6 (0xd0)`。

## 6. 构建、测试与关联文档

```bash
go test -v -count=1 ./firmware/runtime
./scripts/build.sh
```

- 硬件总线时序与内存拆解：[docs/hardware.md](../../docs/hardware.md)
- 验证台账与栈帧实测：[docs/verification.md](../../docs/verification.md)
