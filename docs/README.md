# 文档索引（唯一真相）

> **本目录下的 canonical 文档（见下表）是当前固件与上位机的唯一权威文档。**
> 2026-12-09 已同步全栈架构重构与安全加固：四套固件彻底收敛至 `apprun/{app.go,peripherals.go,oled_ui.go}`（`App`/`AppSpec`，各车仅留 `config.go` + `main.go`，删去 4 份 `io.go`/`ui.go`/`uart.go`）与统一 4KB 栈 `targets/bluepill-4k.json`；`DrainMailboxWithStop` + 5 槽回包杜绝并发急停覆写；`i2cbus.EnterControl/LeaveControl` 接入 STM32 硬件 STOP/BUSY 空闲等待与 `SWRST`+9-clock 运行期自愈；`control.{Arm,Disarm}` 消除 `FAILSAFE_STALL` 重武装误触发，`control/link.go` 统一 `OffboardObstacleGate`（30mm 滞回 + `FLAG_BRAKE`），`avoid.go`/`speed.go` 热路径消除 64 位软除法；`firmware/comm` 按域拆分为 `batch.go`/`system.go`/`chassis.go`/`actuators.go`；`pkg/relay/reassembler.go` 改为槽位复用平铺缓冲；`edge/agent` 切白名单仲裁、Fail-Closed 遥测看门狗与串口致命错误退出；`host/desktop` 拆分 `demo_sim.py` 与 `ui/` 并接入异步写队列与急停优先通道；`scripts/gen-protocol.py --generate/--check` 真正从 `schema.json` 生成 `commands_gen.go` 与 `protocol_gen.py` 并校验 `pkg/relay` 与 `AgentCmd/Rsp` 字段；`vision/sim/sim_core.py` 删除手写 Python `Tracker`，直接驱动 Go `vision/follow/cmd/simstep`。实车验证状态以 `verification.md` 为准。
> 代码路径以 `firmware/app/{akeman,arcade,follow,tt}`、`firmware/{board,comm,control,driver,internal/apprun}`、
> `firmware/examples/*`、`pkg/{protocol,relay,transport,textfmt}`、`edge/agent`、`host/*`、`vision/{capture,detect,follow,sim}` 为准。
> `docs/superpowers/` 是设计与实施过程记录，`docs/stm32-project/` 是更早历史
> 快照；两者只用于追溯，**不得作为修改代码的依据**。

## Canonical 文档

| 文档 | 状态 | 内容 |
|------|------|------|
| [`analysis.md`](analysis.md) | ✅ 当前 | 架构、包职责、P0/P1/P2 发现、资源基线、风险与验证边界（TB6612/速度环/DMA 后复核） |
| [`requirements.md`](requirements.md) | ✅ 当前 | 可作为重新设计唯一输入的需求基线：HR/FR/NFR/IF 编号、用例、状态机、配置默认值、验收标准、追溯矩阵、开放问题 |
| [`algorithms-and-theory.md`](algorithms-and-theory.md) | ✅ 当前 | 速度环前馈+增量 PID、FOPDT+IMC 自动调参、变步长循迹、混控几何、中值滤波、YOLO 双线性/单目测距、IWDG/DMA 数学推导 |
| [`stm32-firmware-flow.md`](stm32-firmware-flow.md) | ✅ 当前 | **STM32 固件代码流程图与执行逻辑导读**（启动、10ms 主循环、安全状态机、UART 双协程、OLED DMA、避障 FSM 与按现象查代码表） |
| [`implementation.md`](implementation.md) | ✅ 当前 | 目录职责、共享运行时 `apprun`、启动顺序、10ms 网格、模式/避障/速度环算法、协议调用链、OLED DMA、驱动加固、调参、故障排查 |
| [`protocol.md`](protocol.md) | ✅ 当前 | 帧格式、CRC-8、命令/结果码、速度环 0x05–0x07、遥测布局、golden 帧、时序、权限矩阵、上位机映射、`schema.json` 一致性校验 |
| [`hardware.md`](hardware.md) | ✅ 当前 | 两车引脚、I2C/DMA 互斥、TB6612/编码器、PS2/超声/IR/循迹、供电、舵机校准、常见故障 |
| [`verification.md`](verification.md) | ✅ 当前（未实车验证） | 编译/测试命令、资源表（含堆估算）、单元测试摘要、实车清单 + TB6612/速度环/DMA 检查（待填）、回归模板 |
| [`known-limitations.md`](known-limitations.md) | ✅ 当前 | 未标定参数、待实车项、DMA/速度环/IWDG/视觉跟随风险与关闭条件 |
| [`../firmware/examples/README.md`](../firmware/examples/README.md) | ✅ 当前 | 分层硬件带电验证指南（含 `watchdog_dma`、`motor_calib`、`speed_pid_tune`、`oled_demo`、`servo_ps2` 等） |
| [`motor-calibration.md`](motor-calibration.md) | ✅ 当前 | TB6612/L298N 极性与死区标定；推荐 `examples/motor_calib` |
| [`pid-tuning-guide.md`](pid-tuning-guide.md) | ✅ 当前 | **三套 PID 实车调参实战手册（新手向）**：航向保持 PI（含 `0x08` 在线热调）、5 路循迹 PD、速度环自动调参与现场速查表 |
| [`speed-pid-tuning.md`](speed-pid-tuning.md) | ✅ 当前 | 速度环标定、`examples/speed_pid_tune` 与 `host/desktop/autotune.py` 联动自动调参 |
| [`person-follow.md`](person-follow.md) | ✅ 当前（未实车） | 树莓派行人跟随：差速固件、俯仰云台、OpenCV/ORT 优化管线、IoU 锁与 PC 调试/仿真入口 |
| [`vision-preview-and-sim.md`](vision-preview-and-sim.md) | ✅ 当前 | Ubuntu PC 实时视频可视化跟踪 Demo（`vision/follow/cmd/preview`）、`UpdateDebug` 契约与双端 3D 闭环仿真器（`sim3d.py`/`sim3d.html`） |
| [`vision-pluggable-detectors.md`](vision-pluggable-detectors.md) | ✅ 当前 | `vision/detect` 三柱可插拔检测架构（Go 驱动自注册 + `vision/models/` 权重组织）、UltraFace 移植原理与人脸控制律几何适配 |
| [`vision-tracking-filter.md`](vision-tracking-filter.md) | ✅ 当前 | 视觉跟踪三层防抖滤波（One-Euro 框滤波、施密特死区滞回、油门斜率限幅与急停旁路）与连续时间 PD 原理及调参指南 |
| [`vision-2d-gimbal-cascade.md`](vision-2d-gimbal-cascade.md) | ✅ 当前 | `vision/` 四柱分层目录重构、二维云台（Pitch+Yaw）快内环 + 差速底盘串级慢外环原理、`CMD_STEERING_GIMBAL` 协议、USB/OV5647 选型与 `VFOVDeg` 30 秒标定 |
| [`yolo-optimization-plan.md`](yolo-optimization-plan.md) | ✅ 当前 | YOLOv8n 静态 INT8 量化、256 分辨率瘦身、YOLO11n/NCNN 评估方案与 `scripts/quantize-yolo-int8.py` |
| [`host-architecture.md`](host-architecture.md) | ✅ 当前 | **上位机可插拔三层架构与 `pkg/relay` 中继协议设计**（模式 A/B/C、UDP 14B 分片复用、Meta+JPEG、`edge/agent` 仲裁与目录收口一览） |
| [`../host/desktop/README.md`](../host/desktop/README.md) | ✅ 当前 | canonical 原生 Qt 桌面上位机（支持串口直连与树莓派 `udp://`） |
| [`../host/bluetooth/Configuration.md`](../host/bluetooth/Configuration.md) | ✅ 当前 | HC-05 AT 配置、rfcomm 绑定与 Ping 链路测试 |

状态含义：✅ 已创建并与当前代码核对。`verification.md` 中的实车项仍全部
为“未执行”，在回填之前不得视为通过。

## 过程文档（设计 / 计划）

| 路径 | 性质 |
|------|------|
| [`superpowers/specs/2026-11-24-flat-firmware-redesign-design.md`](superpowers/specs/2026-11-24-flat-firmware-redesign-design.md) | 扁平共享重构设计 + **As-built**（当前落地） |
| [`superpowers/plans/2026-11-24-flat-firmware-redesign.md`](superpowers/plans/2026-11-24-flat-firmware-redesign.md) | 扁平重构实施计划 |
| `superpowers/specs/2026-11-22-stm32-cars-layered-rewrite-design.md` | 更早分层重写设计，**历史** |
| `superpowers/plans/2026-11-22-*.md` / `2026-11-20-*.md` | 更早计划，**历史** |

过程文档记录“为什么这样改”和当时的取舍；与当前代码不一致时，以 canonical 文档和代码为准。

## 历史归档

| 路径 | 性质 |
|------|------|
| [`stm32-project/`](stm32-project/) | 01–09 号早期分析/需求/实现文档，**历史，不再维护** |
| `legacy/`（仓库根） | 分层重写前的实验目录、旧 `pkg/*`/`sensor/*` 与 AkeMan 备份；不参与正式构建，不保证可编译 |

历史文档中的迁移前入口路径、22 字节 `pkg/ioctrl` 协议、旧 `pkg/oleddma` 的
寄存器/中断方案、`firmware/drivers`（复数）/`ultrasonic`/`tracking`、阻塞轮询
OLED、5 ticker 调度等均已过时。当前 OLED 使用 `driver/oled`（原 oleddma）
整帧 DMA（DMA1_Channel6/I2C1_TX；`Flush`/`FlushAsync`/`WaitIdle` +
`i2cbus.EnterControl`/`RunControl` 抢占与物理 STOP/BUSY 等待及 `SWRST` 自愈）。四套固件入口统一使用 `targets/bluepill-4k.json` 与 `apprun.RunLoop`；行人跟随 `firmware/app/follow` 通过 `cfg.OffboardObstacleGate=true` 启用 `control/link.go` 统一防撞门控。

## 阅读顺序

1. 新读者：**`stm32-firmware-flow.md`（先看流程图建立全貌）** → `analysis.md`（现状）→ `requirements.md`（需求与验收）→ `implementation.md`（细节与调参）。
2. 算法与数学推导：`algorithms-and-theory.md` → `speed-pid-tuning.md`。
3. 改协议：`protocol.md` + `pkg/protocol/schema.json` + `scripts/gen-protocol.py` + `firmware/comm`。
4. 接线/烧录：`hardware.md` + `firmware/board` + `firmware/examples/README.md`。
5. 验证/回归：`verification.md` + `requirements.md` 的验收标准与追溯矩阵。
6. 未标定/风险：`known-limitations.md`。
7. 行人跟随与仿真：`person-follow.md`（整车）→ `../vision/README.md`（视觉原理与导出）→ `vision-preview-and-sim.md`（PC 可视化调试与 3D 仿真）。
8. 追溯设计动机：`superpowers/specs/2026-11-24-flat-firmware-redesign-design.md`（含 As-built）。

## 文档维护规则

- 代码、协议、引脚、默认参数任一变化，必须同步更新对应 canonical 文档；过程文档不要求回填。
- 需求条目使用稳定 ID（`HR-*`、`FR-*`、`NFR-*`、`IF-*`、`AC-*`、`OI-*`）；新增需求追加新编号，不复用已删除编号。
- `requirements.md` 是重新设计的需求输入；实现细节、代码路径与测试名放在追溯矩阵和 `implementation.md`，不要把两者混成一份。
- 文档中的路径一律使用当前路径；只有明确标注“迁移前/历史”时才允许出现旧路径。
