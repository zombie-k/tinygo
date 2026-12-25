# `docs/animations/` — 全栈交互式原理动画目录

> 本目录包含 **6 个 100% 离线零外部依赖的单文件 HTML5 交互式原理沙盘**（纯内联 CSS + SVG/Canvas + 原生 ES6 JS，零 CDN、零构建链、零网络请求）。所有物理参数、时序常数与状态机逻辑均与本仓库 Wave 0–4 实测代码 1:1 对齐。

## 1. 本地打开方式

- **文件管理器双击**：直接双击任意 `01..06-*.html` 文件，浏览器以 `file://` 协议即时运行；
- **命令行打开**（Linux）：
  ```bash
  xdg-open docs/animations/01-stm32-realtime-bus-sched.html
  ```
- 所有页面顶部均内置**跨动画导航栏**，打开任意一个页面后可一键在 01–06 之间自由跳转；每个页面统一提供 **播放 / 暂停 / 单步 / 重置 / 速率调节（0.25x–2.0x）**、实时参数滑条、故障注入按钮与同步示波器/公式面板。

## 2. 6 个交互式原理动画总览

| 编号与文件 | 覆盖源码模块 | 关联权威文档 | 核心可视化原理与推荐交互玩法 |
| :--- | :--- | :--- | :--- |
| [01-stm32-realtime-bus-sched.html](01-stm32-realtime-bus-sched.html) | `firmware/runtime/*`、`firmware/driver/{oled,mpu6050,i2cbus}` | [hardware.md](../hardware.md) · [architecture.md](../architecture.md) | STM32 10 ms 正序 6 阶段管线、20 ms MPU6050 2B 读（~112 µs）、**旧全屏 1025B OLED DMA（23.06 ms > 20 ms 必 `AbortDMA` 饥饿）vs 新 129B 单页 DMA（2.90 ms/页零抢占）**、USART1 `DMA1_Ch4` 非阻塞发包环（<5 µs）与 2500 ms IWDG 看门狗。**玩法**：切换新旧 OLED/UART 模式并点击“注入 I2C 挂死”。 |
| [02-kinematics-speed-maneuver.html](02-kinematics-speed-maneuver.html) | `firmware/control/{kinematics,speed,maneuver}.go` | [control-theory.md](../control-theory.md) | 双画布联动：阿克曼几何内轮下界 `k=0.45`（对比旧 0% 拖胎）、右手系 CCW 左正右负偏航、归一化 `‰` 速度闭环（50 ms 固定斜坡），以及**旧 PC 端 150 ms 滞后+50 ms SlewLimit 脉冲震荡 vs 新 STM32 100 Hz 本地闭环 `CMD_CHASSIS_TURN_ANGLE`（±1.5° + Brake + 100 ms 稳态、断连零过冲）**。**玩法**：拖拽目标角/无线延迟，中途点击“模拟断连”观察两者过冲差异。 |
| [03-safety-mode-fsm.html](03-safety-mode-fsm.html) | `firmware/control/{safety,mode,avoid}.go` | [control-theory.md](../control-theory.md) | 安全优先级金字塔（`FAILSAFE > READY > DISARMED`）、4 模式流转、350 mm / 380 mm（`+30 mm` 迟滞）+ 前向 IR 防撞墙，以及自动避障 4 扇区扫描雷达（90° 舵机静音期 `200 ms` + 3 点中值采样窗 `max(ScanSettleMs, muteMs + 3×60ms) = 380 ms`）。**玩法**：依次注入急停/失联/堵转故障，拖拽障碍距离穿越 350↔380 mm 迟滞区。 |
| [04-protocol-relay-authority.html](04-protocol-relay-authority.html) | `pkg/{protocol,relay}`、`edge/agent/*` | [protocol.md](../protocol.md) · [architecture.md](../architecture.md) | Protocol v2 滑动窗口重同步 + 带外急停直通 + 24B 紧凑遥测字段交互点击查表；PC ↔ Edge ↔ STM32 时序泳道演示 Relay v2 14B 分片/单调 `FrameID` 乱序丢弃、`req_id` 匹配、`ownerGen` 代际令牌拦截迟到帧与主动异步有序退权（`Drive(0,0) → Arm(false) → Mode(RC)`）。**玩法**：点击“注入噪声+急停”“开启乱序”与“PC 急停抢占”。 |
| [05-vision-cascade-tracker.html](05-vision-cascade-tracker.html) | `vision/follow/{params,geometry,filter,safety,scan,tracker}.go` | [control-theory.md](../control-theory.md) | 2D 俯视可拖拽目标 + FPV 双视图沙盘，实时演示针孔 & 5/17 点关键点瞄准测距、One-Euro + 单轴单施密特迟滞 + 零旁路非对称斜坡、云台（AkeMan 平视 **`75°`**）-底盘级联解耦、`HOLD(保持 sonarScale 减速与 AK 18% 地板保护) → REACQUIRE → SCAN(双层 65°/80°)`。**玩法**：直接拖动紫色目标、调高抖动噪声、拉近 C1 声呐并注入瞬时遮挡。 |
| [06-voice-nlu-safety-pipeline.html](06-voice-nlu-safety-pipeline.html) | `host/desktop/voice/*`、`tools/eval-voice-nlu.py` | [voice-pipeline.md](../voice-pipeline.md) | 离线中文语音 8 级全链路沙盘（`AudioGate → SenseVoice → Normalizer → 15s Context → Pre-LLM Gate → Rule NLU (0.10ms) / Ollama (qwen2.5:3b) → Policy Validator → STM32 TurnAngle/Drive`），同步呈现 **132 用例体系** 实测指标（准确率 `100.00%`、零 LLM 覆盖 `95.45%`、4/4 安全硬门禁）。**玩法**：输入任意口语或一键注入急停、主语陷阱、云台反向、视觉接管态、Arcade 无 `ch0` 与 Failsafe 锁存。 |

## 3. 关联文档入口

- 全站知识地图：[docs/README.md](../README.md)
- 工程总览：[README.md](../../README.md)
- 全栈验证门禁：[verification.md](../verification.md)
