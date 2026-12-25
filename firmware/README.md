# `firmware/` — STM32F103C8T6 双车裸机实时固件

## 1. 职责边界

- **负责**：运行在 STM32F103C8T6（Blue Pill，64 KB Flash / 20 KB SRAM / 72 MHz Cortex-M3）上的完整裸机单协程实时控制固件，涵盖板级定义、外设驱动、纯 Go 控制核心、Protocol v2 命令路由、10ms 实时运行时以及 AkeMan / Arcade 双车生产入口与 6 个带板冒烟示例。
- **不负责**：视觉推理、无线 UDP 中继与语音规划（分别归 [edge/](../edge/README.md)、[vision/](../vision/README.md) 与 [host/](../host/README.md)）。

## 2. 目录与模块图谱

| 子目录 | 职责说明 | 模块文档 |
| :--- | :--- | :--- |
| `board/` | PCB 引脚表、TIM1–4 定时器归属、PCA9685 通道、IWDG 看门狗与 JTAG 释放 | [board/README.md](board/README.md) |
| `driver/` | 10 个底层外设驱动（含 6 个 SHA-256 锁定保护文件、129B 分页 OLED DMA 与非阻塞超声） | [driver/README.md](driver/README.md) |
| `control/` | 零硬件依赖、主机可全测的纯 Go 控制核（安全门控、运动学、速度环、航向环、100Hz 定角/定距机动、避障、循迹、云台） | [control/README.md](control/README.md) |
| `comm/` | 编译期常量 `Caps` DCE 裁剪的 Protocol v2 命令路由与动作/应答批处理 | [comm/README.md](comm/README.md) |
| `runtime/` | 单协程 10ms 主循环调度、USART1 DMA1_Ch4 TX 环、I2C1 防饥饿 OLED 刷新与 PS2 单状态机 | [runtime/README.md](runtime/README.md) |
| `app/` | `akeman` 与 `arcade` 双车实车标定常量与 `main` 入口 | [app/README.md](app/README.md) |
| `examples/` | 6 个核心外设独立带板硬件冒烟示例（`motor`/`servo`/`mpu6050`/`sonar`/`ps2`/`oled`） | [examples/README.md](examples/README.md) |

## 3. 核心架构与资源预算

| 指标 | AkeMan 实测 | Arcade 实测 | 硬红线 |
| :--- | ---: | ---: | :---: |
| Flash (`.text + .data`) | **46,180 B** | **45,076 B** | ≤ 63,000 B |
| Static RAM (`.data + .bss`) | **6,176 B** | **6,176 B** | ≤ 12,288 B |
| `(*runtime.App).Run` 栈帧 | **816 B** | **800 B** | 主协程栈 4,096 B |
| 控制/协议热路径堆分配 | **0 allocs/op** | **0 allocs/op** | == 0 |

## 4. 固件分层与单拍流水线

```mermaid
flowchart TB
  App["app/{akeman,arcade} (编译期常量 Caps + 标定表)"] --> RT["runtime (单协程 10ms 调度 + DMA1_Ch4 TX + 分页 OLED)"]
  RT --> Comm["comm (Protocol v2 命令分发)"]
  RT --> Ctrl["control (100Hz 纯 Go 控制核心)"]
  RT --> Drv["driver/* (TB6612/PCA9685/MPU6050/HC-SR04/OLED/PS2/Encoder/Line)"]
  Drv --> Board["board (PCB 引脚 + TIM1-4 + IWDG)"]
```

## 5. 对外接口与关键不变量

- **单协程无后台栈**：彻底取消独立 UART 接收协程，主循环开头直接排空 USART1 中断 RX 环，净省 4,096 B SRAM。
- **严禁引入重标准库**：固件侧严禁导入 `fmt`、`strconv`、`float64`、`reflect` 或闭包装箱；数字格式化统一用 `pkg/textfmt`，时间戳统一 `uint32` 毫秒。
- **锁定驱动红线**：严禁修改 `driver/ps2/{playstation,button_state}.go`、`driver/dwt/dwt.go`、`driver/oled/{abort_stm32f103,abort_stub,recover}.go`。

## 6. 构建、测试与关联文档

```bash
# 运行全部主机可测的固件控制/通信/驱动单测
go test -count=1 ./firmware/control ./firmware/comm ./firmware/runtime ./firmware/driver/...

# 编译双车并执行 63KB Flash / 12KB RAM 预算校验
./scripts/build.sh
```

- 硬件引脚、定时器与标定真相源：[docs/hardware.md](../docs/hardware.md)
- 控制理论与闭环机动原语：[docs/control-theory.md](../docs/control-theory.md)
- 验证门禁与体积台账：[docs/verification.md](../docs/verification.md)
