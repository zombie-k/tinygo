# 全栈系统架构与纵向链路设计

> 本文档是 `github.com/zombie-k/tinygo` 系统架构、软硬件职责边界、端到端数据/控制链路、并发锁序不变量与依赖拓扑的唯一真相源。具体硬件引脚见 [hardware.md](hardware.md)，协议细节见 [protocol.md](protocol.md)，控制算法推导见 [control-theory.md](control-theory.md)。

## 1. 系统全景拓扑

本工程将机器人系统严格划分为三层物理计算域 + 一个跨层共享协议域，通过单一真相源 `pkg/protocol/schema.json` 实现 Go（STM32 / 树莓派 / CLI）与 Python（PC 驾驶舱 / 离线语音 / 仿真）三端对齐：

```mermaid
flowchart TB
  subgraph Host["PC 控制台域 (Python / Go)"]
    GUI["host/desktop (Qt 驾驶舱 + 脏刷新 UI + Auto-Tune)"]
    Voice["host/desktop/voice (SenseVoice + Rule NLU + 可中断 Ollama)"]
    CLI["host/ioctl (Go CLI) & host/bluetooth (btctl)"]
    Voice --> GUI
  end

  subgraph Edge["车端树莓派边缘域 (Go, 可选 -tags ort)"]
    Agent["edge/agent (Hub: 控制权仲裁 + 串口桥接 + UDP Relay v2)"]
    Cap["vision/capture (rpicam ISP 180° / GoCV 三缓冲)"]
    Det["vision/detect (统一 ORTDetector + 5 插件)"]
    Fol["vision/follow (级联控制律 + C1 传感融合)"]
    Cap --> Det --> Fol --> Agent
  end

  subgraph MCU["STM32F103C8T6 裸机实时域 (TinyGo 单协程 100Hz)"]
    RT["firmware/runtime (10ms 拍表 + DMA1_Ch4 TX + 129B 分页 OLED)"]
    Comm["firmware/comm (编译期 Caps DCE 命令路由)"]
    Ctrl["firmware/control (安全门控 + 速度/航向/机动/避障/循迹/云台)"]
    Drv["firmware/driver/* & board (TB6612 / PCA9685 / MPU6050 / HC-SR04 / PS2 / OLED)"]
    RT --> Comm --> Ctrl --> Drv
  end

  GUI <-->|"Wi-Fi UDP Relay v2 (:9000)"| Agent
  CLI <-->|"serial:// 或 udp://"| Agent
  GUI -.->|"USB / 蓝牙 SPP 直连 (Protocol v2)"| RT
  Agent <-->|"UART1 115200bps (Protocol v2)"| RT
```

## 2. 软硬件与跨层职责切分（第一性原理边界）

| 能力领域 | 归属层 | 第一性原理切分依据 |
| :--- | :--- | :--- |
| 100 Hz 安全门控（急停、500ms 死人开关、堵转、前向 350mm 防撞） | **STM32 固件** | 无线链路与树莓派随时可能卡顿或断连，最终执行安全必须驻留硬实时 MCU |
| 50ms 速度闭环、100 Hz 本地定角旋转 (`TurnAngle`) 与定距直行 (`DriveDistance`) | **STM32 固件** | 本地 20 ms MPU6050 与 50 ms 编码器延迟远低于无线链路（150–300 ms），消除断连盲转过冲与 SlewLimit 拍频震荡 |
| 自动避障（4 扇区扫描）与五路循迹 PID | **STM32 固件** | 依赖高频超声/红外/循迹传感器，无需上位机参与即可独立运行 |
| 串口独占桥接、PC vs 视觉控制权仲裁、UDP 多客户端分发 | **树莓派 `edge/agent`** | 避免多进程抢串口；在车端本地完成控制权原子切换与 `ownerGen` 令牌拦截 |
| 相机采集、ONNX 推理、云台-底盘级联跟踪与 C1 软防撞 | **树莓派 `vision/*`** | 神经网络算力与 CSI 高速图像流属于边缘算力域，控制指令经 `edge/agent` 限频下发 STM32 |
| 驾驶舱仪表盘、Auto-Tune 辨识寻优、离线中文语音规划与宏步骤编排 | **PC `host/desktop`** | 复杂 UI、FOPDT/IMC 浮点辨识与本地 ASR/LLM 推理属于人机交互与任务规划域，动作原语下沉给 STM32 执行 |

## 3. 四条端到端纵向链路

### 3.1 实时遥控与手动驾驶链路（最低延迟通道）
- **本地手柄路径**：`PS2 软 SPI (50ms 快读)` → `runtime.PS2Runner`（单状态机）→ `control.UpdateWithCaps` → `ArcadeMix / AckermannMix` → `SpeedState` → `ApplySafety` → `TB6612 / PCA9685`。
- **PC 无线驾驶路径**：`JoystickPad / 键盘` → `MainWindow`（单命令工作线程 `_urgent_cmd` 归零，零线程风暴）→ `CarSession`（`_stop_gen` 防急停复活）→ `Relay v2 ChanProtoTx` → `edge/agent.sendControlledFrame`（校验 `OwnerPC`）→ `STM32 USART1 RX` → `comm` → `control` → 执行器。

### 3.2 遥测回传与驾驶舱增量刷新链路
- `STM32 runtime` 每 `100 ms` 将传感器与控制器热状态组装为 **24B Protocol v2 紧凑遥测**（含独立 `SteerDeg`、`UptimeMs16`、`OdomDelta`、`ManeuverState`、`SensorBits`）并写入 128B USART1 `DMA1_Ch4` 非阻塞发送环（主循环耗时 `< 20 µs`）。
- `edge/agent` 串口读线程解码并缓存最新遥测，同步广播 `ChanProtoRx` 并在媒体帧中以 **24B 原生二进制**附带（零 300B JSON 膨胀）。
- `host/desktop/session.py` 更新唯一 `TelemetrySnapshot`、追加单套 600 点历史 `deque` 并置位 `dirty_bits`；`MainWindow` 通过 `consume_dirty()` 按需重绘脏分区（静默/断开态零空转重绘）。

### 3.3 树莓派视觉采集、检测与级联跟踪链路
- `vision/capture` 通过 `rpicam-vid`（硬件 ISP `--rotation 180` + 64B stride 对齐）或 GoCV 写入三缓冲 `FrameSlot`，经 1-buffered 通知通道 `WaitAcquire` 零忙等唤醒推理线程。
- 推理线程**在采图前捕获 `ownerGen`**，调用统一 `detect.ORTDetector` 输出规范 `[]detect.Box`（含 5 点人脸 / 17 点 COCO 骨架），结合 STM32 遥测适配的 `follow.SensorFeedback` 推进 `Tracker.Step`，经 `SubmitVisionCommandForGen(gen, cmd)` 校验代际一致后入槽。
- `edge/agent` 100 Hz 视觉驱动循环按 `follow.LinkSched` 节拍经 `sendControlledFrame(OwnerVision, gen, frame)` 落盘串口，确保切回 PC 或急停后零旧帧泄漏。

### 3.4 离线中文语音与 STM32 闭环机动链路
- `VoiceBarPlugin`（V 键 5 重焦点防呆）或 `voice_cli.py` 采集语音 → `AudioGate` → 惰性 CPU `SenseVoice` → `nlu.py`（归一化 + 15s 短程上下文 + 0ms 规则快轨，覆盖 95.45% 零 LLM 用例）或可中断 `OllamaPlanner` → `SafetyValidator`（静态 + 双向主体守卫 + 虚拟状态推演 + 硬限幅）。
- 校验通过后由 `runner.py` 编排步骤：原地旋转直发 `CMD_CHASSIS_TURN_ANGLE`（CCW+，>180° 自动分段），定距直行直发 `CMD_CHASSIS_DRIVE_DIST`，持续监听遥测 `ManeuverState` 收口；即使无线链路瞬间断开，STM32 仍在本地 100 Hz 精准刹停。

## 4. 全栈并发模型与锁序不变量

| 子系统 | 并发模型 | 锁序 / 关键不变量 |
| :--- | :--- | :--- |
| **STM32 `firmware/runtime`** | 严格**单协程** + 4 级中断 | 中断优先级：`IRQ_USART1 (0xc0)` > `TIM1 (0xc1)` > `DMA1_Ch4 UART1_TX (0xc8)` > `DMA1_Ch6 OLED (0xd0)`；仅用关中断短临界区保护 TX 环与 EXTI 读数 |
| **树莓派 `edge/agent`** | 串口 RX + UDP RX + 100Hz 视觉驱动 + 异步退权 + 推理线程 | **唯一合法嵌套锁序 `carMu -> ownerMu.RLock`**；严禁持有 `ownerMu` 时获取 `carMu`；`runSession` 共享可取消 `runCtx`，串口连续失败 10 次立即取消并汇合退出 |
| **Go `pkg/transport` UDP** | 独立 `rxLoop` + `keepaliveLoop` + `callbackLoop` | 媒体帧重组与回调投递与控制面 `Request`/`RequestAgentCmd(req_id)` 完全隔离，零阻塞 |
| **PC `host/desktop/session.py`** | 读线程 + 保活线程 + 单命令工作线程 + Qt 主线程 | 仅 2 把锁 `_io_lock` / `_state_lock`，**永不在持有 `_state_lock` 时执行阻塞 I/O 或获取 `_io_lock`**；Auto-Tune 通过 `SessionTarget` 复用活跃连接，急停按钮恒可用 |

## 5. Go 包依赖 DAG（严格无环与固件隔离边界）

```mermaid
flowchart BT
  TextFmt["pkg/textfmt"]
  Proto["pkg/protocol"]
  Board["firmware/board"]
  Drv["firmware/driver/*"]
  Ctrl["firmware/control"]
  Comm["firmware/comm"]
  RT["firmware/runtime"]
  App["firmware/app/{akeman,arcade}"]

  Cap["vision/capture"]
  Det["vision/detect (+5 plugins)"]
  Fol["vision/follow"]
  Relay["pkg/relay"]
  Trans["pkg/transport"]
  Agent["edge/agent"]
  Ioctl["host/ioctl"]

  Drv --> Board
  Ctrl --> Proto
  Ctrl --> Drv
  Comm --> Proto
  Comm --> Ctrl
  RT --> Board
  RT --> Drv
  RT --> Ctrl
  RT --> Comm
  RT --> Proto
  RT --> TextFmt
  App --> RT
  App --> Board
  App --> Ctrl
  App --> Drv

  Cap --> Det
  Fol --> Det
  Relay --> Proto
  Relay --> Det
  Relay --> Fol
  Trans --> Proto
  Trans --> Relay
  Agent --> Proto
  Agent --> Relay
  Agent --> Trans
  Agent --> Cap
  Agent --> Det
  Agent --> Fol
  Ioctl --> Proto
  Ioctl --> Trans
```

- **固件隔离铁律**：`firmware/*`、`pkg/protocol`、`pkg/textfmt` 绝不导入 `pkg/relay`、`pkg/transport`、`vision/*` 或任何引入堆分配/64 位软除法的重标准库。
- **视觉分层铁律**：`vision/detect` 位于视觉最底层（零内部依赖），`vision/follow` 仅依赖 `vision/detect`，`pkg/relay` 单向复用两者类型，彻底消除 DTO 镜像。

## 6. 交互式原理动画直达

本架构文档的四条纵向链路与并发栅栏均配套离线单文件 HTML5 交互沙盘（总览见 [animations/README.md](animations/README.md)）：

- STM32 单协程 10 ms 实时拍表与总线防饥饿：[01-stm32-realtime-bus-sched.html](animations/01-stm32-realtime-bus-sched.html)
- 串口 Protocol v2、UDP Relay v2 与 `ownerGen` 控制权栅栏：[04-protocol-relay-authority.html](animations/04-protocol-relay-authority.html)
- 运动控制、安全门控、视觉级联与语音链路：[02-kinematics-speed-maneuver.html](animations/02-kinematics-speed-maneuver.html) · [03-safety-mode-fsm.html](animations/03-safety-mode-fsm.html) · [05-vision-cascade-tracker.html](animations/05-vision-cascade-tracker.html) · [06-voice-nlu-safety-pipeline.html](animations/06-voice-nlu-safety-pipeline.html)
