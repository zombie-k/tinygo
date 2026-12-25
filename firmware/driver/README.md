# `firmware/driver/` — STM32F103 底层外设驱动集

## 1. 职责边界

- **负责**：封装 STM32F103 上 10 类外设的寄存器级/总线级驱动与硬件无关数学逻辑（标定换算、距离换算、按键状态、电机方向逻辑），提供可主机单测的纯逻辑文件与 STM32 零分配热路径实现。
- **不负责**：多传感器融合控制律（归 [firmware/control](../control/README.md)）与 10ms 主循环编排（归 [firmware/runtime](../runtime/README.md)）。

## 2. 目录与子包图谱

| 子包 | 锁定状态 | 核心职责与实时特性 |
| :--- | :---: | :--- |
| `dwt/` | **SHA-256 锁定** | Cortex-M3 DWT `CYCCNT` 微秒计时器（`dwt.go`，零字节修改） |
| `ps2/` | **SHA-256 锁定** | PS2 手柄四线软 SPI 驱动与按键边沿机（`playstation.go`、`button_state.go` 零字节修改，含 `button_state_test.go`） |
| `oled/` | **核心 3 文件锁定** | SSD1306 128×64 驱动：`abort_*.go`/`recover.go` 逐字节锁定；增量升级 129B 单页 DMA（`FlushPageAsync`，2.90 ms）、单缓冲 `[8]pageFrame`（1,032 B）与 `.rodata` 常量字库 `const font5x7Data`（省 475 B RAM） |
| `i2cbus/` | 可维护 | I2C1 协作锁、控制抢占与 9 时钟总线挂死硬件恢复（`bus.go`、`hw_stm32f103.go`、`hw_stub.go`） |
| `motor/` | 可维护 | TB6612FNG 20 kHz 驱动与方向/死区/刹车纯逻辑（`tb6612.go`、`logic.go`） |
| `servo/` | 可维护 | PCA9685 50 Hz 舵机驱动与全仓唯一 µs/角度换算真相源（`controller.go`、`math.go`） |
| `encoder/` | 可维护 | TIM2/TIM3 4× 正交编码器寄存器直读与 50ms 速度/里程增量采样（`hardware.go`） |
| `mpu6050/` | 可维护 | 2B/6B 陀螺仪突发读（~100 µs）、静止零偏校准、32 位分裂累加器梯形积分（零 `int64` 软除，`mpu6050.go`） |
| `sonar/` | 可维护 | HC-SR04 EXTI 双沿中断 + DWT 非阻塞测距（12 µs 触发、>8 边沿 EMI 熔断、`TryRead` 一次性消费，`hcsr04.go`、`distance.go`） |
| `line/` | 可维护 | 5 路低有效反射循迹采样与格式化（`sensor.go`、`format.go`） |

## 3. 核心物理量纲与硬件不变量

| 驱动 | 物理单位与约定 | 实时与内存红线 |
| :--- | :--- | :--- |
| `servo/math.go` | 脉宽 `µs [500..2500]`，逻辑角 `[0..180°]`，`Turn [-100..100]` | 全仓唯一角度↔µs 公式源，`control` 层直接委托 |
| `mpu6050` | 偏航 `YawCentiDeg (0.01°)`，角速度 `0.01°/s`，32 位分裂小数 `yawFrac [0..65535]` | 50 Hz 突发读零堆分配、零 `int64` 除法 |
| `oled` | 单页 DMA = `1B ctrl(0x40) + 128B pix = 129 B` | 400 kHz I2C1 仅耗 `2.90 ms`，彻底杜绝被 20 ms MPU 截断 |
| `sonar` | 回波脉宽 `µs` → 单程距离 `mm`（`d = us * 1715 / 10000`） | 零 Echo 忙等，中断内仅记录时间戳与边沿计数 |

## 4. I2C1 共享总线调度流

```mermaid
flowchart LR
  MPU["每 20ms: i2cbus.RunControl -> MPU6050 2B 突发读 (~0.1ms)"] --> Servo["PCA9685 舵机更新 (按需)"]
  Servo --> Page["紧接发起 1 页 129B OLED DMA (2.90ms, DMA1_Ch6)"]
  Page -->|19ms 空窗充裕| Done["DMA 完成中断 -> i2cbus.Unlock()"]
```

## 5. 锁定驱动与安全红线

- **绝对零字节改动清单**（受 `scripts/check-isolation.sh` SHA-256 强制门禁保护）：
  - `ps2/playstation.go`、`ps2/button_state.go`
  - `dwt/dwt.go`
  - `oled/abort_stm32f103.go`、`oled/abort_stub.go`、`oled/recover.go`
- `i2cbus.Lock()` 具备有界自旋上限（~30–50 ms），远低于 2500 ms IWDG 超时，永不因总线异常导致看门狗前死锁。

## 6. 构建、测试与关联文档

```bash
go test -count=1 ./firmware/driver/motor ./firmware/driver/servo ./firmware/driver/mpu6050 ./firmware/driver/ps2 ./firmware/driver/sonar ./firmware/driver/line ./firmware/driver/i2cbus
./scripts/check-isolation.sh
```

- 硬件引脚、I2C1 时序预算与标定表：[docs/hardware.md](../../docs/hardware.md)
- 硬件冒烟独立示例：[firmware/examples/README.md](../examples/README.md)
