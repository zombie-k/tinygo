# `edge/agent/` — `car-agent` 车端控制权中枢与中继代理

## 1. 职责边界

- **负责**：将 STM32 串口透传至 UDP 订阅者、管理 `OwnerPC` / `OwnerVision` 与四态视觉（`off`/`stream`/`detect`/`track`）的原子转换、维护 `ownerGen` 代际令牌栅栏、执行主动/被动退权逻辑，并在 `-tags ort` 构建下以 100 Hz 驱动视觉跟踪与图传广播。
- **不负责**：检测器推理与跟踪控制律细节（委托 [vision/detect](../../vision/detect/README.md) 与 [vision/follow](../../vision/follow/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `main.go` | CLI 参数解析、rpicam 选项构造与共享 `runCtx` 生命周期编排 `runSession`（防串口断连死锁） |
| `authority.go` | `Hub` 核心状态、`(Owner, VisionMode, ownerGen)` 原子状态机、主动有序三帧退权与被动降级 |
| `serial_bridge.go` | `stm32Port` 接口、唯一受控写栅栏 `sendControlledFrame`（`carMu -> ownerMu.RLock`）、TX 错误统计与遥测缓存 |
| `udp_relay.go` | UDP 订阅者表（3.5s TTL）、`ChanProtoTx`/`ChanAgentCmd` 分发、`req_id` 精确应答与紧凑媒体帧广播 |
| `vision_driver.go` | `Hub.Run` 主运行循环、100 Hz 视觉驱动循环（与 `follow.LinkSched` 协同）及异步退权协程 |
| `vision_ort.go` | `//go:build ort` 视觉插件实现：阻塞唤醒 `FrameSlot.WaitAcquire`、采图前捕获 `ownerGen`、零 `Clone` JPEG 编码 |
| `vision_stub.go` | `//go:build !ort` 无 OpenCV/ORT 时的零依赖编译桩 |
| `hub_test.go` | 控制权并发竞态、串口断连无死锁退出、`req_id` 应答、退权序与 TX 错误计数单测（6 组 `Test*`） |

## 3. 核心锁序与代际令牌不变量

| 锁 / 令牌 | 级别 / 语义 | 严格不变量 |
| :--- | :--- | :--- |
| `carMu -> ownerMu.RLock` | 唯一合法嵌套锁序 | 严禁在持有 `ownerMu` 时再去获取 `carMu`，杜绝 AB-BA 死锁 |
| `ownerGen uint64` | 单调递增代际号 | 视觉采图前捕获 `gen`，写入指令槽与串口落盘双重校验 `owner==Vision && ownerGen==gen` |
| `stm32Mu` | 遥测快照读写锁 | 仅保护 `stm32Tel` 值拷贝（1.5s 过期），不与 I/O 锁嵌套 |
| `subMu` / `udpMu` | 订阅表与 UDP 写锁 | 广播先在 `subMu.RLock` 下拷贝快照再发包 |

## 4. 控制权与退权状态流

```mermaid
flowchart LR
  Track["OwnerVision + VisionTrack"] -->|"PC 主动切 PC / Detect / Stream"| Active["pendingRelease -> 异步有序三帧: Drive(0,0) -> Arm(false) -> Mode(RC)"]
  Track -->|"PC 急停 / PS2 抢占 / 串口异常"| Passive["dropVisionToPC (被动降级, 不发 Mode(RC), 防覆写 PS2)"]
  PC["OwnerPC + Off/Stream/Detect"] -->|"PC 请求 VisionTrack"| Enter["ownerGen++ -> ClearVisionCommand -> ResetTracker"]
  Enter --> Track
```

## 5. 对外接口与关键不变量

- **不变量 `VisionTrack <=> OwnerVision`**：切换至 `track` 必伴随 `OwnerVision` 并清空旧指令槽/复位跟踪器；切换至 `detect`/`stream`/`off` 必退回 `OwnerPC`。
- **急停最高优先**：PC 发来 `System.Stop` / `Chassis.Stop` 时无论当前 Owner 为何均经 `sendCarFrame` 立即直通 STM32 并触发被动降级。
- **零 300B JSON 遥测膨胀**：媒体帧将缓存的 `protocol.Telemetry` 编码为 24B 原生二进制附于 `[meta_json]` 与 `[jpeg]` 之间。

## 6. 构建、运行与关联文档

```bash
# 无视觉纯中继构建与竞态测试
go test -race -count=1 ./edge/agent
go build -o /tmp/car-agent ./edge/agent

# 树莓派完整视觉版（需 opencv4 + onnxruntime）
go build -tags ort -o /tmp/car-agent ./edge/agent
./car-agent -port /dev/serial0 -baud 115200 -listen :9000 -vision-mode detect -camera-backend rpicam -model vision/models/yolo/yolov8n-320.onnx
```

- Relay v2 信道与 `req_id` 协议：[docs/protocol.md](../../docs/protocol.md)
- 全栈架构与锁序设计：[docs/architecture.md](../../docs/architecture.md)
