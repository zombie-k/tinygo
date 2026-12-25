# `docs/` — 全栈权威知识地图（Single Source of Truth）

> 本目录是 `github.com/zombie-k/tinygo` 独立工程的**唯一深度原理与规范真相源**。严格遵守 **SSOT 分工原则**：每项事实（引脚、标定、协议、算法、验证数据）仅在对应权威文档中维护一次，各目录 `README.md` 仅提供职责摘要与跳转链接，杜绝跨文档重复抄写与事实漂移。

## 1. 权威文档索引

| 文档 | 唯一负责的知识主题（SSOT 边界） | 主要关联源码 |
| :--- | :--- | :--- |
| [architecture.md](architecture.md) | 全栈分层拓扑、四条端到端纵向数据/控制链路、软硬件职责切分、并发锁序不变量与 Go 包依赖 DAG | `firmware/`、`edge/agent/`、`vision/`、`host/desktop/` |
| [hardware.md](hardware.md) | STM32F103C8T6 PCB 引脚表、TIM1–4 定时器归属、PCA9685 ch0–ch3 通道、AkeMan(`75°`)/Arcade(`80°`) 实车标定表、I2C1 400kHz 时序预算、20KB SRAM 预算与物料清单 | `firmware/board/board.go`、`firmware/app/*/config.go`、`targets/` |
| [protocol.md](protocol.md) | Protocol v2 串口帧格式、命令码全表、24B 紧凑遥测位图、7B Status，以及 Relay v2 14B UDP 分片、`req_id` 控制面与紧凑媒体帧规范 | `pkg/protocol/schema.json`、`pkg/protocol/`、`pkg/relay/`、`host/desktop/protocol.py` |
| [control-theory.md](control-theory.md) | 阿克曼几何内轮比、归一化 `‰` 速度闭环、IMU 航向保持、100 Hz 本地闭环 `TurnAngle`/`DriveDistance`、自动避障扇区扫描、视觉针孔/关键点测距与云台-底盘级联控制律 | `firmware/control/`、`vision/follow/`、`vision/sim/` |
| [voice-pipeline.md](voice-pipeline.md) | 离线中文语音控车全管线（AudioGate → SenseVoice → 归一化/上下文/规则 NLU → 可中断 Ollama → 安全校验器 → STM32 原语）、安全红线与 132 用例评测体系 | `host/desktop/voice/`、`tools/eval-voice-nlu.py` |
| [verification.md](verification.md) | 全栈 12 步门禁清单、实测双车 Flash/RAM/`App.Run` 栈帧/LLVM DCE/单测数/NLU 评测精确台账，以及实车架空/落地分步验收步骤 | `scripts/test.sh`、`scripts/build.sh`、`scripts/check-isolation.sh` |

## 2. 按角色快速阅读路径

- **首次上手 / 搭建开发环境**：[工程根 README](../README.md) → [architecture.md](architecture.md) → [verification.md](verification.md)
- **焊接 PCB / 固件标定 / 烧录排障**：[hardware.md](hardware.md) → [firmware/README.md](../firmware/README.md) → [firmware/examples/README.md](../firmware/examples/README.md)
- **修改通信协议 / 接入新上位机**：[protocol.md](protocol.md) → [pkg/protocol/README.md](../pkg/protocol/README.md) → [pkg/relay/README.md](../pkg/relay/README.md)
- **调优运动控制 / 视觉跟随**：[control-theory.md](control-theory.md) → [firmware/control/README.md](../firmware/control/README.md) → [vision/follow/README.md](../vision/follow/README.md)
- **调试离线中文语音与安全策略**：[voice-pipeline.md](voice-pipeline.md) → [host/desktop/voice/README.md](../host/desktop/voice/README.md)

## 3. 全栈模块 README 快速导航

| 层次 | 目录文档入口 |
| :--- | :--- |
| 工程与构建设施 | [根目录](../README.md) · [targets](../targets/README.md) · [scripts](../scripts/README.md) · [tools](../tools/README.md) |
| 共享基础库 (`pkg/`) | [pkg](../pkg/README.md) · [protocol](../pkg/protocol/README.md) · [relay](../pkg/relay/README.md) · [transport](../pkg/transport/README.md) |
| STM32 固件 (`firmware/`) | [firmware](../firmware/README.md) · [board](../firmware/board/README.md) · [driver](../firmware/driver/README.md) · [control](../firmware/control/README.md) · [comm](../firmware/comm/README.md) · [runtime](../firmware/runtime/README.md) · [app](../firmware/app/README.md) · [examples](../firmware/examples/README.md) |
| 边缘与视觉 (`edge/`, `vision/`) | [edge](../edge/README.md) · [agent](../edge/agent/README.md) · [vision](../vision/README.md) · [capture](../vision/capture/README.md) · [detect](../vision/detect/README.md) · [follow](../vision/follow/README.md) · [sim](../vision/sim/README.md) |
| 上位机与语音 (`host/`) | [host](../host/README.md) · [ioctl](../host/ioctl/README.md) · [bluetooth](../host/bluetooth/README.md) · [desktop](../host/desktop/README.md) · [ui](../host/desktop/ui/README.md) · [voice](../host/desktop/voice/README.md) |

## 4. 交互式原理动画（零外部依赖单文件 HTML5 沙盘）

全部 6 个交互式原理动画位于 [animations/README.md](animations/README.md)，均采用纯内联 CSS/Canvas/ES6 JS 构建（零 CDN、零网络依赖，双击即可 `file://` 本地运行），并与本文档体系一一对应：

1. [01-stm32-realtime-bus-sched.html](animations/01-stm32-realtime-bus-sched.html) — **STM32 10ms 实时拍表与 I2C1 总线调度**：可视化 129B 单页 OLED DMA（`2.90 ms`）对比旧全屏 1025B（`23.06 ms` 必 `AbortDMA` 饥饿）、20 ms MPU6050 2B 读、USART1 `DMA1_Ch4` 非阻塞发包环及 2500 ms IWDG 看门狗。
2. [02-kinematics-speed-maneuver.html](animations/02-kinematics-speed-maneuver.html) — **阿克曼/差速运动学、速度闭环与 100 Hz 定角机动**：双画布对比几何内轮下界（`k=0.45`）与旧 PC 端 150 ms 滞后脉冲震荡 vs 新 STM32 本地闭环 `CMD_CHASSIS_TURN_ANGLE`（`±1.5°` + `Brake` + 100 ms 稳态、断连零过冲）。
3. [03-safety-mode-fsm.html](animations/03-safety-mode-fsm.html) — **安全门控金字塔与自动避障状态机**：演示 `FAILSAFE > READY > DISARMED` 仲裁、4 模式流转、4 扇区扫描静音窗（90° 静音 `200 ms` + 3 点中值采样窗 `380 ms`）与 350 mm / 380 mm（`+30 mm` 迟滞）+ 前向 IR 防撞墙。
4. [04-protocol-relay-authority.html](animations/04-protocol-relay-authority.html) — **Protocol v2 帧同步、Relay v2 分片与控制权代际栅栏**：演示滑动窗口抗噪、带外急停直通、24B 遥测交互位图、14B 分片/单调 `FrameID` 乱序丢弃、`req_id` 匹配、`ownerGen` 令牌拦截与主动异步退权（`Drive(0,0) -> Arm(false) -> Mode(RC)`）。
5. [05-vision-cascade-tracker.html](animations/05-vision-cascade-tracker.html) — **二维云台-底盘级联视觉跟踪沙盘**：2D 俯视可拖拽目标 + FPV 双视图，演示针孔/5&17 点关键点测距、One-Euro + 单轴单施密特迟滞 + 零旁路斜坡、AkeMan 平视 `75°` 云台-底盘级联解耦、`HOLD(保 sonarScale 与 AK 18% 地板) -> REACQUIRE -> SCAN`。
6. [06-voice-nlu-safety-pipeline.html](animations/06-voice-nlu-safety-pipeline.html) — **离线中文语音 NLU 与安全校验管线**：交互注入急停、同音纠偏、主语陷阱、云台反向、视觉接管态、Arcade 无 `ch0` 与 Failsafe 锁存，逐级高亮规则快轨 / Ollama 与 132 用例评测体系。
