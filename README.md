# TinyGo 双车全栈机器人工程（`github.com/zombie-k/tinygo`）

> 面向 **STM32F103C8T6（Blue Pill）裸机实时固件 + 树莓派边缘视觉代理 + Python Qt 原生驾驶舱与离线语音控制** 的 100% 自包含全栈机器人仓库，服务 **AkeMan**（阿克曼/差速双模 + 二维云台）与 **Arcade**（差速 + 二维云台）双车平台。

## 1. 职责边界

- **本仓库负责**：从 STM32 裸机 10ms 实时控制、Protocol v2 / Relay v2 跨端通信、树莓派 ONNX 视觉检测与云台-底盘级联跟踪，到 PC 端 Qt 驾驶舱、速度环自动调参（Auto-Tune）与离线中文语音控车的全链路软件、构建脚本与权威文档。
- **明确不负责**：3D 机械结构件 CAD 建模、立创 EDA 原理图/PCB 工程导出文件以及大型 ONNX 权重文件托管（权重按需本地下载并通过 SHA-256 校验）。

## 2. 目录与模块图谱

| 目录 | 职责说明 | 模块文档 |
| :--- | :--- | :--- |
| `firmware/` | STM32F103C8T6 裸机单协程实时固件（双车共用，编译期 `Caps` DCE 裁剪） | [firmware/README.md](firmware/README.md) |
| `pkg/` | Go 跨层共享零冗余底座：`protocol`（SSOT）、`relay`、`transport`、`textfmt` | [pkg/README.md](pkg/README.md) |
| `edge/` | 树莓派车端边缘代理 `car-agent`（串口桥接、控制权仲裁、UDP 中继与 100Hz 视觉驱动） | [edge/README.md](edge/README.md) |
| `vision/` | 视频采集（GoCV/rpicam）、统一 ONNX 推理底座（5 插件）、级联跟踪与 3D 物理仿真 | [vision/README.md](vision/README.md) |
| `host/` | PC 端 Qt 驾驶舱、离线语音控制、蓝牙运维与 `ioctl` Go CLI | [host/README.md](host/README.md) |
| `targets/` | TinyGo STM32F103C8T6 链接脚本与 4KB 主协程栈配置 | [targets/README.md](targets/README.md) |
| `scripts/` | 全栈构建、烧录、协议三端代码生成、隔离核验与 12 步总门禁 | [scripts/README.md](scripts/README.md) |
| `tools/` | 离线 ASR 模型强校验下载、语音 NLU 评测、树莓派 GPIO 诊断与 INT8 量化 | [tools/README.md](tools/README.md) |
| `docs/` | 全栈深度权威文档体系（SSOT 单一真相源，零跨文档重复抄写） | [docs/README.md](docs/README.md) |

## 3. 核心架构与全栈约定

| 核心事实 | 全栈锁定真相 |
| :--- | :--- |
| Go 模块名与隔离边界 | `github.com/zombie-k/tinygo`，零越界父目录相对路径，零宿主机绝对路径 |
| 坐标系与转向符号 | 右手坐标系：偏航 `YawCentiDeg` 与 `CMD_CHASSIS_TURN_ANGLE` **CCW 左转为正，CW 右转为负** |
| 云台 Pitch 水平中位 | **AkeMan = `75°`（`1333 µs`）**；**Arcade = `80°`（`1389 µs`）**；Yaw 中位均为 `90°`（`1500 µs`） |
| 通信协议 | 串口 **Protocol v2**（24B 紧凑遥测 + 7B Status + `TURN_ANGLE`/`DRIVE_DIST`）；无线 **Relay v2**（14B 分片 + `req_id` + 紧凑媒体帧） |
| STM32 实时模型 | 单协程 10ms 节拍 + USART1 DMA1_Ch4 128B 发送环 + OLED 129B 单页 DMA + `.rodata` 字库 |

## 4. 端到端数据流总览

```mermaid
flowchart LR
  PC["host/desktop (Qt 驾驶舱 / 离线语音)"] <-->|"UDP Relay v2 (14B 分片 + req_id)"| Edge["edge/agent (car-agent)"]
  PC -.->|"USB/BT 串口直连 (Protocol v2)"| STM32["firmware/app/{akeman,arcade} (STM32F103)"]
  Cam["vision/capture -> detect -> follow"] --> Edge
  Edge <-->|"UART1 115200bps (Protocol v2)"| STM32
  PS2["PS2 手柄 (软 SPI)"] --> STM32
```

## 5. 关键红线与不变量

- **协议单一真相源**：严禁手改 `pkg/protocol/generated_gen.go`、`pkg/relay/generated_gen.go` 与 `host/desktop/protocol_gen.py`，一律修改 `pkg/protocol/schema.json` 后执行 `python3 scripts/gen-protocol.py --generate`。
- **锁定底层驱动零改动**：`ps2/playstation.go`、`ps2/button_state.go`、`dwt/dwt.go` 与 `oled/{abort_stm32f103,abort_stub,recover}.go` 受 `scripts/check-isolation.sh` SHA-256 逐字节保护。
- **固件零分配与硬预算**：Flash `≤ 63,000 B`、静态 RAM `≤ 12,288 B`、控制与协议热路径 `AllocsPerRun == 0`。

## 6. 快速上手、构建测试与权威文档

```bash
# 全栈 12 步自动化门禁（gofmt + 隔离/SHA-256 + 协议 SSOT + Go -race + Qt 离屏 + 132 用例 NLU）
./scripts/test.sh

# 编译 AkeMan / Arcade 双车固件并自动校验 Flash/RAM 预算门禁
./scripts/build.sh

# 烧录固件（支持 akeman | arcade 短名，默认 ST-Link SWD，加 --uart 走串口）
./scripts/flash.sh akeman

# 启动 Qt 驾驶舱（离线高保真仿真 / 串口直连 / 树莓派 UDP 中继）
python3 host/desktop/main.py --demo --demo-car akeman
python3 host/desktop/main.py --port /dev/ttyUSB0 --baud 115200
python3 host/desktop/main.py --port udp://192.168.1.50:9000
```

- 深度文档总索引：[docs/README.md](docs/README.md)
- 系统架构与纵向链路：[docs/architecture.md](docs/architecture.md)
- 硬件引脚与双车标定：[docs/hardware.md](docs/hardware.md)
- 验证门禁与实测台账：[docs/verification.md](docs/verification.md)
- 交互式原理动画（6 个零依赖单文件 HTML5 沙盘）：[docs/animations/README.md](docs/animations/README.md)（[01 总线调度](docs/animations/01-stm32-realtime-bus-sched.html) · [02 运动与闭环](docs/animations/02-kinematics-speed-maneuver.html) · [03 安全与避障](docs/animations/03-safety-mode-fsm.html) · [04 协议与权鉴](docs/animations/04-protocol-relay-authority.html) · [05 视觉级联](docs/animations/05-vision-cascade-tracker.html) · [06 离线语音](docs/animations/06-voice-nlu-safety-pipeline.html)）
