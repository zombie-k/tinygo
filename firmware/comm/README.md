# `firmware/comm/` — Protocol v2 编译期裁剪命令路由器

## 1. 职责边界

- **负责**：将 `protocol.Mailbox` 排出的请求帧批量路由为响应帧（`Reply`）、单拍驾驶/机动快照（`control.HostInput`）以及需在控制步之前落地的硬件预控制动作（`Action`：舵机直写、云台设置、IMU 清零等）。
- **不负责**：串口底层收发与帧字节解析（归 [pkg/protocol](../../pkg/protocol/README.md) 与 [firmware/runtime](../runtime/README.md)）及闭环控制律执行（归 [firmware/control](../control/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `handler.go` | `Handler`、`Batch`（固定数组零分配）、`Action` 枚举与批量入口 `HandleBatchWithStopInto`（带外急停最高优先短路） |
| `system.go` | `DEV_SYSTEM` 路由：`STOP`、`PING`（在途机动期刷新 Offboard 心跳）、`STATUS`（7B 响应含 `Caps`）、`SET_MODE`、`SET_READY`、`SET_TELEMETRY` |
| `chassis.go` | `DEV_CHASSIS` 路由：`STOP`、`DRIVE`、`WHEEL`、`SET_LINE_PID`、`SET_LEVEL`、`SET_SPEED_PID`、`SET_CLOSED_LOOP`、`SET_MAX_PULSES`、`SET_HEADING_PID`、`SET_STEER_STRATEGY`、`TURN_ANGLE`、`DRIVE_DIST` |
| `actuators.go` | `DEV_STEERING` / `DEV_SONAR` / `DEV_IMU` 路由：转向角度/脉宽/回中、双轴云台、声呐舵机、IMU `RESET_YAW` |
| `handler_test.go` | 命令权限、能力裁剪、7B Status、机动原语解码与急停短路单测 |

## 3. 核心数据结构与能力门控

| 类型 | 内存布局 | 职责说明 |
| :--- | :--- | :--- |
| `Batch` | 固定数组 `Replies[MAX_BATCH+1]` + `Actions[MAX_BATCH]` + `Host control.HostInput` | 静态驻留 `runtime.App`，零堆分配 |
| `Action` | `{Kind ActionKind, Value1, Value2 uint16}` | 传递须在本拍控制之前生效的外设/IMU 动作 |
| `caps control.Caps` | 编译期常量标量参数 | 逐函数透传，不支持能力直接返回 `RESULT_UNSUPPORTED` 并触发 LLVM DCE |

## 4. 命令批处理流

```mermaid
flowchart LR
  Frames["Mailbox 批量帧 + 带外急停"] --> StopCheck{"含急停帧?"}
  StopCheck -->|是| Short["立即 control.Stop() + 清空本拍驾驶/动作 + 逐帧回 OK"]
  StopCheck -->|否| Route["按 DEV 分发 (system / chassis / actuators)"]
  Route --> Out["Batch {Replies, Actions, HostInput}"]
```

## 5. 对外接口与关键不变量

- **单协程零分配**：`HandleBatchWithStopInto` 直接写入预分配 `*Batch`，全程 `AllocsPerRun == 0`。
- **在途机动心跳不抢占**：`MODE_OFFBOARD` 执行 `TurnAngle`/`DriveDistance` 期间，上位机 `PING`/`STATUS` 仅刷新 `LastDriveMs` 维持 500ms 链路存活，不会打断在途机动；新 `DRIVE`/`WHEEL`/`STOP` 则立即抢占取消机动。
- **权限门控严格一致**：写底盘/执行器命令要求 `MODE_OFFBOARD`（`PERM_DRIVE`）；`STOP` 与只读查询任意模式放行。

## 6. 构建、测试与关联文档

```bash
go test -v -count=1 ./firmware/comm
```

- Protocol v2 命令码、载荷与错误码全表：[docs/protocol.md](../../docs/protocol.md)
- 上游调用点：[firmware/runtime/README.md](../runtime/README.md)
