# 文档索引（唯一真相）

> **本目录下的 canonical 文档（见下表）是当前固件与上位机的唯一权威文档。**
> 2026-12-20 已完成两车终极收口：全仓仅保留 `firmware/app/akeman` 与 `firmware/app/arcade` 两套全功能固件（移除 `firmware/app/follow` 与 `arcade/{enc,tt}`，视觉跟随回归为任意车型的 `MODE_OFFBOARD + CAP_GIMBAL`）；`board.PCB` 统一维护引脚与 PCA9685 舵机通道表（`ch0` 前轮转向、`ch1` 超声扫描、`ch2` 云台 Yaw、`ch3` 云台 Pitch）；`DEV_STEERING` `0x01/0x02/0x03`（ch0）与 `0x04`（ch2/ch3）语义严格分离；`apprun/{app.go,peripherals.go,oled_ui.go}` 提供统一 8 行 OLED 布局与 `targets/bluepill-4k.json` 4KB 栈；`DrainMailboxWithStop` + 5 槽回包杜绝并发急停覆写；`i2cbus.EnterControl/LeaveControl` 接入 STM32 硬件 STOP/BUSY 空闲等待与 `SWRST`+9-clock 运行期自愈；`control.{Arm,Disarm}` 消除 `FAILSAFE_STALL` 重武装误触发，`control/link.go` 统一 `OffboardObstacleGate`（30mm 滞回 + `FLAG_BRAKE`），`avoid.go`/`speed.go` 热路径消除 64 位软除法；`firmware/comm` 按域拆分为 `batch.go`/`system.go`/`chassis.go`/`actuators.go`；`pkg/relay/reassembler.go` 改为槽位复用平铺缓冲；`edge/agent` 切白名单仲裁、Fail-Closed 遥测看门狗与串口致命错误退出；`host/desktop` 拆分 `demo_sim.py` 与 `ui/` 并接入异步写队列与急停优先通道；`scripts/gen-protocol.py --generate/--check` 真正从 `schema.json` 生成 `commands_gen.go` 与 `protocol_gen.py` 并校验 `pkg/relay` 与 `AgentCmd/Rsp` 字段；`vision/sim/sim_core.py` 删除手写 Python `Tracker`，直接驱动 Go `vision/follow/cmd/simstep`。实车验证状态以 `verification.md` 为准。
> 代码路径以 `firmware/app/{akeman,arcade}`、`firmware/{board,comm,control,driver,internal/apprun}`、
> `firmware/examples/*`、`pkg/{protocol,relay,transport,textfmt}`、`edge/agent`、`host/*`、`vision/{capture,detect,follow,sim}` 为准。
> `docs/superpowers/` 是设计与实施过程记录，只用于追溯，**不得作为修改代码的依据**；更早历史快照（原 `docs/stm32-project/`）已移入 Git 历史，仓库内仅保留 `legacy/` 历史代码归档。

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
| [`speed-pid-tuning.md`](speed-pid-tuning.md) | ✅ 当前 | **三套 PID 实车调参总指南**：航向保持 PI/PID（`0x08` 热调）、5 路循迹 PD、速度环自动调参（`autotune.py` / `examples/speed_pid_tune`）与现象速查表 |
| [`person-follow.md`](person-follow.md) | ✅ 当前（未实车） | **视觉跟随整车部署实操**：树莓派 `edge/agent`、差速固件、PC 预览与 3D 仿真桥接（`cmd/preview` / `sim3d`）、摄像头选型与 `VFOVDeg` 30 秒标定、INT8 量化 |
| [`vision-design.md`](vision-design.md) | ✅ 当前 | **视觉架构与控制律设计**：`vision/` 四柱架构、可插拔检测器（YOLO/UltraFace）、三层防抖滤波（One-Euro/滞回/斜率）、二维云台快内环 + 底盘串级慢外环与 `CMD_STEERING_GIMBAL` |
| [`host-architecture.md`](host-architecture.md) | ✅ 当前 | **上位机可插拔三层架构与 `pkg/relay` 中继协议设计**（模式 A/B/C、UDP 14B 分片复用、Meta+JPEG、`edge/agent` 仲裁、`ioctl`/`gamepad`/`bluetooth` 与权限速查） |
| [`../host/desktop/README.md`](../host/desktop/README.md) | ✅ 当前 | canonical 原生 Qt 桌面上位机（支持串口直连与树莓派 `udp://`） |
| [`../host/bluetooth/Configuration.md`](../host/bluetooth/Configuration.md) | ✅ 当前 | HC-05 AT 配置、rfcomm 绑定与 Ping 链路测试 |

状态含义：✅ 已创建并与当前代码核对。`verification.md` 中的实车项仍全部
为“未执行”，在回填之前不得视为通过。

## 过程文档（设计 / 计划）

| 路径 | 性质 |
|------|------|
| [`superpowers/specs/2026-11-24-flat-firmware-redesign-design.md`](superpowers/specs/2026-11-24-flat-firmware-redesign-design.md) | 扁平共享重构设计 + **As-built**（当前落地） |
| [`superpowers/specs/2026-11-24-flat-firmware-redesign-approaches.md`](superpowers/specs/2026-11-24-flat-firmware-redesign-approaches.md) | 扁平共享重构方案对比 |
| [`superpowers/plans/2026-11-24-flat-firmware-redesign.md`](superpowers/plans/2026-11-24-flat-firmware-redesign.md) | 扁平重构实施计划 |
| [`superpowers/specs/2026-11-25-tt-firmware-design.md`](superpowers/specs/2026-11-25-tt-firmware-design.md) | TT 两轮车固件设计 |
| [`superpowers/plans/2026-11-25-tt-firmware.md`](superpowers/plans/2026-11-25-tt-firmware.md) | TT 固件实施计划 |
| [`superpowers/plans/2026-11-26-person-follow.md`](superpowers/plans/2026-11-26-person-follow.md) | 行人跟随实施计划 |

过程文档记录“为什么这样改”和当时的取舍；与当前代码不一致时，以 canonical 文档和代码为准。

## 历史归档

| 路径 | 性质 |
|------|------|
| `legacy/`（仓库根） | 仓库内唯一历史快照：旧 `pkg/*`/`sensor/*`、旧版 `host/{gui,pi4b,desktop_old_ui}` 与 AkeMan 备份；不参与正式构建，不保证可编译（原 `docs/stm32-project/` 早期快照已移入 Git 历史） |

历史文档中的迁移前入口路径、22 字节 `pkg/ioctrl` 协议、旧 `pkg/oleddma` 的
寄存器/中断方案、`firmware/drivers`（复数）/`ultrasonic`/`tracking`、阻塞轮询
OLED、5 ticker 调度等均已过时。当前 OLED 使用 `driver/oled`（原 oleddma）
整帧 DMA（DMA1_Channel6/I2C1_TX；`Flush`/`FlushAsync`/`WaitIdle` +
`i2cbus.EnterControl`/`RunControl` 抢占与物理 STOP/BUSY 等待及 `SWRST` 自愈）。两套固件入口（`akeman` / `arcade`）统一使用 `targets/bluepill-4k.json` 与 `apprun.App.Run`，均默认开启 `CAP_GIMBAL` 与 `cfg.OffboardObstacleGate=true` 以支持视觉跟随。

## 阅读顺序

1. 新读者：**`stm32-firmware-flow.md`（先看流程图建立全貌）** → `analysis.md`（现状）→ `requirements.md`（需求与验收）→ `implementation.md`（细节与调参）。
2. 算法与 PID 实车调参：`algorithms-and-theory.md` → `speed-pid-tuning.md`。
3. 改协议：`protocol.md` + `pkg/protocol/schema.json` + `scripts/gen-protocol.py` + `firmware/comm`。
4. 接线/烧录：`hardware.md` + `firmware/board` + `firmware/examples/README.md`。
5. 验证/回归：`verification.md` + `requirements.md` 的验收标准与追溯矩阵。
6. 未标定/风险：`known-limitations.md`。
7. 视觉跟随与仿真：`person-follow.md`（部署、PC 预览、3D 仿真、标定与量化）→ `vision-design.md`（架构、检测器、防抖滤波与二维云台串级）→ `../vision/README.md`。
8. 追溯设计动机：`superpowers/specs/2026-11-24-flat-firmware-redesign-design.md`（含 As-built）。

## 文档维护规则

- 代码、协议、引脚、默认参数任一变化，必须同步更新对应 canonical 文档；过程文档不要求回填。
- 需求条目使用稳定 ID（`HR-*`、`FR-*`、`NFR-*`、`IF-*`、`AC-*`、`OI-*`）；新增需求追加新编号，不复用已删除编号。
- `requirements.md` 是重新设计的需求输入；实现细节、代码路径与测试名放在追溯矩阵和 `implementation.md`，不要把两者混成一份。
- 文档中的路径一律使用当前路径；只有明确标注“迁移前/历史”时才允许出现旧路径。
