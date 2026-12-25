# `firmware/board/` — STM32F103C8T6 PCB 板级定义与硬件保护

## 1. 职责边界

- **负责**：维护自研 PCB 的唯一引脚与 PCA9685 通道真相源（`board.PCB`）、TIM1–TIM4 硬件定时器归属约定、独立看门狗 IWDG 与复位原因读取，以及释放 PA15/PB3/PB4 的 `DisableJTAG()`。
- **不负责**：外设通信协议与状态机（归 [firmware/driver](../driver/README.md)）及具体车型标定参数（归 [firmware/app](../app/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `board.go` | `Pins` 结构体、唯一全局引脚表 `PCB` 与电机 PWM 定时器 `MotorPWMTimer = &machine.TIM4` |
| `iwdg.go` | STM32F103 IWDG 独立看门狗启动（`EnableWatchdog`）、喂狗（`FeedWatchdog`）与 `RCC_CSR` 复位原因读取（`TakeResetReason`） |
| `iwdg_stub.go` | 非 `tinygo` 主机单测环境的空实现桩，保证纯 Go 单测顺利编译 |
| `jtag.go` | `DisableJTAG()` 写 `AFIO_MAPR.SWJ_CFG = 0b010`（关闭 JTAG、保留 SWD），释放 `PA15`/`PB3`/`PB4` 给 5 路循迹 |

## 3. 核心硬件资源归属

| 硬件资源 | 归属 | 关键约束 |
| :--- | :--- | :--- |
| `TIM1` | TinyGo 系统节拍（`time.Now`/`Sleep`） | 必须执行 `scripts/patch-tinygo-f103-tick.sh` |
| `TIM2` / `TIM3` | 左轮（PA0/PA1）/ 右轮（PA6/PA7）4× 硬件正交编码器 | 硬件滤波 `0xF1F1`，直接读取 CNT |
| `TIM4` | TB6612 双路 20 kHz 电机 PWM（PB8/PB9） | `TIM4.Channel` 会触碰只写位域 `SWJ_CFG`，构造 TB6612 后必须二次调用 `DisableJTAG()` |
| `I2C1` (PB6/PB7) | 400 kHz 共享总线：OLED(`0x3C`) / PCA9685(`0x40`) / MPU6050(`0x68`) | 由 `driver/i2cbus` 与 `runtime` 错峰调度 |
| `PCA9685` ch0–ch3 | `ch0`=前轮转向 / `ch1`=声呐 / `ch2`=云台 Yaw / `ch3`=云台 Pitch | 双车物理通道唯一约定 |

## 4. 启动硬件初始化流

```mermaid
flowchart LR
  Early["runtime.EarlyInit -> DisableJTAG + 拉低 AIN/BIN"] --> Boot["BootSequence -> TakeResetReason + dwt.Enable"]
  Boot --> Motor["motor.NewTB6612(TIM4) -> 二次 DisableJTAG()"]
  Motor --> WDG["board.EnableWatchdog(2500ms) -> 10ms 循环 FeedWatchdog"]
```

## 5. 对外接口与关键不变量

- `DisableJTAG()` 只关闭 JTAG、**永远保留 SWD（PA13/PA14）**，保证 ST-Link 随时可烧录恢复。
- IWDG 按标称 40 kHz LSI 配置 2500 ms 超时；即使 LSI 实测偏快至 60 kHz，仍提供 ≥1660 ms 窗口，远大于 10 ms 节拍与阻塞式 PS2 重配间隔。
- 双车共用同一 `board.PCB`，绝不保留旧兼容别名。

## 6. 构建、测试与关联文档

```bash
# 通过双车编译核验 board 引脚与 TIM1 补丁门禁
./scripts/build.sh
```

- 完整引脚映射、供电与物料清单：[docs/hardware.md](../../docs/hardware.md)
- 运行时启动序：[firmware/runtime/README.md](../runtime/README.md)
