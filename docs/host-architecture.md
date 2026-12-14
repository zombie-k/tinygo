# 上位机可插拔三层架构与 `pkg/relay` 中继协议设计

> **Canonical 设计文档** — 描述 `pkg/{protocol,relay,transport}`、`edge/agent`、`host/desktop` 的统一传输架构、三种运行拓扑、控制权仲裁与目录收口职责。

---

## 1. 设计目标与三种可插拔拓扑

本仓库服务 4 套 STM32 固件（`akeman` / `arcade` / `tt` / `follow`）。所有上位机工具通过**统一端点字符串**屏蔽底层传输介质，使上位机可像外设一样“即插即拔”，在三种部署形态间无缝切换，且业务流程完全一致：

```mermaid
flowchart LR
  subgraph ModeA["模式 A：PC 直连 STM32（无树莓派）"]
    PC_A["PC 上位机\ndashboard_qt / ioctl / gamepad"] -- "serial:///dev/ttyUSB0\n或 /dev/rfcomm0" --> STM32_A["STM32\nakeman/arcade/tt/follow"]
  end

  subgraph ModeC["模式 C：树莓派直连 STM32（树莓派是唯一主上位机）"]
    PI_C["树莓派 edge/agent\n(-listen '' 或无 PC 订阅)\n零 JPEG / 零 UDP 开销"] -- "serial:///dev/ttyUSB0" --> STM32_C["STM32\nfollow 等固件"]
  end

  subgraph ModeB["模式 B：树莓派车端中枢 + PC 远程控制与渲染"]
    PC_B["PC 上位机\ndashboard_qt / ioctl / preview"] <-- "udp://<pi-ip>:9000\npkg/relay 单端口双工" --> PI_B["树莓派 edge/agent\n串口独占 + 控制权仲裁 + 可选视觉插件"]
    PI_B -- "serial:///dev/ttyUSB0" --> STM32_B["STM32\nakeman/arcade/tt/follow"]
  end
```

### 关键特性
- **模式 A（PC 直连）**：PC 传 `--port /dev/ttyUSB0` 或 `/dev/rfcomm0` 直接读写 `pkg/protocol` 帧。
- **模式 C（树莓派独立主上位机）**：树莓派运行 `edge/agent`（`-listen ""` 或无人订阅时），直接独占 STM32 串口并运行本地视觉跟随闭环；**无 PC 订阅者时跳过 JPEG 编码与 UDP 发包，零额外开销**。
- **模式 B（PC 经树莓派接入）**：PC 只需把端点改为 `--port udp://<树莓派IP>:9000`，即可透明获得：
  1. 原样透传的 STM32 协议控制、调参、10Hz 遥测与示波器曲线；
  2. 同步打包的实时摄像头画面 + 检测框 + 决策状态叠加渲染；
  3. 一键切换控制权（`PC 远程直控` ↔ `树莓派本地视觉闭环`）与在线调节 `Yaw/Pitch Kp/Kd`。

---

## 2. 中继模式 UDP 协议：`pkg/relay`

`pkg/relay`（Go）与 `host/desktop/relay.py`（Python）实现完全一致的二进制规范，**仅依赖标准库，零 OpenCV/GUI 耦合，服务全部 4 套固件的中继模式**。

### 2.1 14 字节 UDP 分片信封（MTU ≤ 1200B）

```text
Offset  Size  Field         说明
0..1    2B    Magic         0xCA 0xFE（过滤杂包）
2       1B    Version       0x01
3       1B    Channel       逻辑通道号（见下表）
4..7    4B    FrameID       uint32 BE，发送端单调递增逻辑帧号
8..9    2B    ChunkIdx      uint16 BE，当前分片序号（0 .. TotalChunks-1）
10..11  2B    TotalChunks   uint16 BE，总分片数（>=1，小包恒为 1）
12..13  2B    PayloadLen    uint16 BE，本片有效载荷字节数
14..    N     Payload       分片数据
```

**容错重组规则（`Reassembler`）**：
- `TotalChunks == 1` 的小包（所有控制指令、遥测、信令）零缓存直出；
- 多片大帧（`MEDIA_FRAME`）按 `(Channel, FrameID)` 分配槽位、按 `ChunkIdx` 乱序填片、重复片幂等忽略；
- 收齐 `TotalChunks` 立刻回调上层；任意分片丢失时超过 `250ms` 或槽位满即自动淘汰最旧残帧，**无需 `EndMarker`，绝不会串帧或阻塞后续新帧**。

### 2.2 五条复用逻辑通道（单 UDP 端口全双工）

| Channel | 名称 | 方向 | 载荷 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `0x01` | `PROTO_TX` | PC → Pi | 原始 `pkg/protocol` 帧 (`AA 55 ... ED`) | PC 控制/调参 STM32，协议层完全透明 |
| `0x02` | `PROTO_RX` | Pi → PC | 原始 `pkg/protocol` 帧 (`RSP`/`EVT`) | STM32 应答与 10Hz 遥测原样回传 |
| `0x03` | `AGENT_CMD` | PC → Pi | UTF-8 JSON | 订阅心跳、切换控制权、在线调 `Kp/Kd`、复位跟踪器 |
| `0x04` | `AGENT_RSP` | Pi → PC | UTF-8 JSON | 车端中枢状态、控制权与视觉参数回显 |
| `0x05` | `MEDIA_FRAME` | Pi → PC | `[4B metaLen BE][JSON Meta][原始 JPEG]` | 图、框、STM32 `protocol.Telemetry`（24B 单一真相源）、控制输出同帧同步封装 |

### 2.3 为什么 `MEDIA_FRAME` 采用“JSON Meta + 原始 JPEG”而非 Protobuf？

| 维度 | `[4B len][JSON Meta][原始 JPEG]` | Protobuf |
| :--- | :--- | :--- |
| **体积占比** | Meta 仅 ~400–700B，JPEG 约 20–40KB，Meta 仅占 **< 2%**；JPEG 原样二进制拼在尾部，**零 Base64 膨胀** | Meta 省 ~200B（占整帧不到 0.7%），收益可忽略 |
| **编解码耗时** | 树莓派 4B 上编码 600B JSON < **0.05 ms**（仅为推理 20ms 的 0.25%、JPEG 编码 3ms 的 1.6%） | ~0.02 ms，差距完全不可感知 |
| **工程维护** | Go/Python 标准库零依赖，无需安装 `protoc` / 生成代码，抓包可读 | 需引入 `protoc`、`protoc-gen-go`、`protobuf` Python 运行时与双端同步流程 |

因此采用 **二进制定长帧头 + 轻量 JSON Meta + 原始二进制 JPEG** 是带宽、CPU 与可维护性的最优平衡。

### 2.4 动态订阅机制（免写死 PC IP）
- PC 连接 `udp://<树莓派IP>:9000` 后，客户端自动每 `1s` 发一次 `AGENT_CMD({"op":"subscribe","want_video":true/false})`；
- `ioctl`/`gamepad` 默认 `want_video=false`（只收轻量 `PROTO_RX`，零视频带宽）；`dashboard_qt.py` / `preview -udp` 自动设 `want_video=true`；
- 树莓派记录来包地址，若 `3.5s` 未收到心跳自动过期删除；所有视频订阅者退出后立即停止 JPEG 编码，恢复模式 C 零开销。

---

## 3. 车端唯一中枢 `edge/agent` 与控制权仲裁

`edge/agent` 位于顶层 `edge/`（与 `firmware/`、`host/` 构成下位机 / 边缘端 / PC 上位机三层对称结构），以可选编译标签 `-tags ort` 挂载视觉插件：
- **普通构建（`go build ./edge/agent`）**：零 OpenCV/ORT 依赖，服务 `akeman` / `arcade` / `tt` 的纯串口中继与遥测广播；
- **视觉构建（`go build -tags ort ./edge/agent`）**：挂载 `vision/capture`（`FrameSlot` 三缓冲）+ `vision/detect`（YOLO/UltraFace）+ `vision/follow`（连续时间速度型 PD）。

```mermaid
stateDiagram-v2
  [*] --> OwnerPC: 纯中继启动 (-vision=false)
  [*] --> OwnerVision: 视觉启动 (-vision=true)

  OwnerVision --> OwnerPC: PC 发 STOP (最高优先抢占)
  OwnerVision --> OwnerPC: AGENT_CMD set_owner=pc
  OwnerPC --> OwnerVision: AGENT_CMD set_owner=vision

  state OwnerVision {
    [*] --> VisionClosedLoop: 树莓派本地 100ms 控 STM32\n白名单放行只读查询，其余写命令回 BUSY\nFail-Closed 遥测看门狗 + 串口连错 10 次退出
  }
  state OwnerPC {
    [*] --> PCRelay: PC PROTO_TX 直通 STM32\n树莓派视觉仅检测+图传，不输出动作
  }
```

### 安全边界
1. **急停绝对最高优先**：无论 `DEV_SYSTEM/CMD_SYSTEM_STOP` 还是 `DEV_CHASSIS/CMD_CHASSIS_STOP`，一旦到达立即抢占控制权切回 `OwnerPC` 并转发给 STM32。
2. **闭环零网络抖动与视频分片让路**：在 `OwnerVision` 模式下，视觉控制闭环跑在树莓派本地直连 STM32；`ChanMediaFrame` 大 JPEG 分片按 8 包节拍释放 `udpMu` 并短休眠（250µs），避免阻塞遥测与急停 RSP。
3. **白名单仲裁与 Fail-Closed 看护**：`OwnerVision` 下仅白名单放行明确只读请求（`Ping`/`Status`/`Sonar.Read`/`Line.Read`/`IMU.ReadYaw`），一切运动、舵机与调参写命令（含 `SetClosedLoop`/`SetMaxPulses`/`SetTelemetry`）均返回 `RESULT_BUSY`；宽限期后若从未收到遥测、遥测超时或 STM32 退出 Offboard+Armed，严格 Fail-Closed 交还控制权给 `OwnerPC`；连续 10 次串口错误主动退出 `Hub.Run` 供上层重启重连。
4. **桌面端无锁护送与无急停/重连竞态**：`host/desktop/client.py` 拆分 `_lock`/`_tx_lock` 并引入 `_conn_gen` 代数令牌防止异步断连后僵尸句柄复活；`ground_station.py` 用 `_tx_lock` 串行化驾驶、150ms 保活与 `emergency_stop()`，杜绝急停后残留旧驾驶帧；`autotune.py` 在 UDP 模式下连接即下发 `OP_SET_OWNER: pc`。

---

## 4. `host/` 目录收口与职责一览（相同职责只留一份）

旧版重复实现（`host/gui/`、`host/pi4b/`、`host/desktop/{app.py,dashboard_py.py,web_server.py,web_ui.html}`）已统一归档至 `legacy/host/`。当前生产目录每个模块职责唯一、互不重叠：

| 路径 | 语言 | 唯一职责 | 支持端点 |
| :--- | :--- | :--- | :--- |
| **`pkg/protocol/`** | Go | STM32 底层串口帧、命令、枚举、24B 遥测与全部请求帧构造单一真相源（`schema.json`） | — |
| **`pkg/relay/`** | Go | 跨固件中继模式 UDP 14B 分片重组、多通道复用、`MEDIA_FRAME` 与中枢信令 | `udp://` |
| **`pkg/transport/`** | Go | Go 侧纯统一传输层（含 `ParseEndpoint`，供 `edge/agent`、`host/{ioctl,gamepad}`、`vision/follow/cmd/preview` 共用） | `serial://` / `udp://` |
| **`edge/agent/`** | Go | 树莓派边缘车端中枢（模式 C 独立运行 & 模式 B 中继+视觉插件） | 串口 → STM32；UDP → PC |
| **`host/ioctl/`** | Go | 单命令 CLI 调试工具 | `serial://` / `udp://` |
| **`host/gamepad/`** | Go | Switch/Xbox 手柄 20Hz 驾驶工具 | `serial://` / `udp://` |
| **`host/bluetooth/`** | Python | HC-05 蓝牙扫描/AT 配置/rfcomm 绑定（`btctl.py`） | 串口 / Bluetooth |
| **`host/desktop/`** | Python | **唯一原生 Qt 桌面上位机**（见下表 7 个文件） | `serial://` / `udp://` / `--demo` |

### `host/desktop/` 内部 7 个核心文件职责

| 文件 | 职责 |
| :--- | :--- |
| `protocol.py` | STM32 帧编解码与 CRC-8（由 `scripts/gen-protocol.py --check` 校验一致） |
| `relay.py` | 与 `pkg/relay` 对齐的 Python 中继 UDP 分片与 `MEDIA_FRAME` 编解码（零外部依赖） |
| `client.py` | 统一客户端 `CarClient`（`SerialClient` 别名）：透明收发 `serial://` 与 `udp://` |
| `autotune.py` | 速度环 FOPDT 辨识 + IMC + 闭环自动整定纯算法 |
| `ground_station.py` | 地面站核心引擎（无 GUI 依赖）：状态缓存、150ms 保活、Demo 仿真、日志/CSV |
| `dashboard_qt.py` | **唯一原生 Qt 界面**（PyQt5/PySide6）：底盘态势 + **视觉与树莓派实时渲染/控制权/调参** + 示波器 + PID/Auto-Tune + 日志 |
| `main.py` / `run.sh` | 统一命令行入口（`--port` / `--demo` / `--list-ports` / `--self-test`） |

---

## 5. 三种模式实操命令速查

### 模式 A：PC 直连 STM32（无需树莓派）
```bash
python3 host/desktop/main.py --port /dev/ttyUSB0 --baud 115200
# 或 Go CLI
go run ./host/ioctl -port /dev/ttyUSB0 status
```

### 模式 C：树莓派直连 STM32（无 PC，树莓派是唯一主上位机）
```bash
# 纯视觉自主运行（不开网络端口，零 JPEG/UDP 开销）
go run -tags ort ./edge/agent \
  -port /dev/ttyUSB0 -listen "" \
  -vision -camera 0 -rotate 180 -track-mode gimbal \
  -model vision/models/ultraface/version-RFB-320.onnx
```

### 模式 B：树莓派车端中枢 + PC 远程控制与实时渲染
**树莓派侧**：
```bash
# 1) akeman / arcade / tt（纯中继，无需 OpenCV/ORT）：
go run ./edge/agent -port /dev/ttyUSB0 -listen :9000

# 2) follow（挂载视觉插件 + 向 PC 推 Meta+JPEG）：
go run -tags ort ./edge/agent \
  -port /dev/ttyUSB0 -listen :9000 \
  -vision -camera 0 -rotate 180 -track-mode gimbal \
  -model vision/models/ultraface/version-RFB-320.onnx
```

**PC 侧（任选以下工具，流程与直连串口完全一致）**：
```bash
# 1) 原生 Qt 地面站（同时看实时渲染画面、切控制权、调 Kp/Kd、控底盘与示波器）
python3 host/desktop/main.py --port udp://<树莓派IP>:9000

# 2) 轻量 OpenCV 远程预览窗口（+ 可选 3D 仿真桥接）
go run -tags ort ./vision/follow/cmd/preview -udp udp://<树莓派IP>:9000

# 3) 命令行单条指令 / 手柄（自动走 UDP 透传）
go run ./host/ioctl -port udp://<树莓派IP>:9000 status
go run ./host/gamepad -port udp://<树莓派IP>:9000
```

---

## 6. 命令行工具速查（`ioctl` / `gamepad` / `bluetooth`）

- **`host/ioctl` 与 `host/gamepad`**：均经 `pkg/transport.Open` 接入，同时支持直连串口（`/dev/ttyUSB0`、`/dev/rfcomm0`）与树莓派中继 `udp://<ip>:9000`：
  ```bash
  # ioctl 常用子命令：ping / status / mode offboard / arm 1 / drive 40 10 / wheel 30 -30 /
  # pid / speedpid / closedloop / maxpulses / level / servo 0 90 / servo-pulse 0 1500 / sonar / stop
  go run ./host/ioctl -port /dev/ttyUSB0 status
  go run ./host/ioctl -port udp://192.168.1.50:9000 stop
  # gamepad 手柄 20Hz 驾驶（需先 Offboard + Arm）
  go run ./host/gamepad -port /dev/rfcomm0
  ```
- **`host/bluetooth`（HC-05 配置工具 `btctl.py`）**：
  ```bash
  python3 host/bluetooth/btctl.py doctor
  python3 host/bluetooth/btctl.py at-scan --port /dev/ttyUSB0
  python3 host/bluetooth/btctl.py bind --mac AA:BB:CC:DD:EE:FF --apply
  python3 host/bluetooth/btctl.py link-test --port /dev/rfcomm0
  python3 host/bluetooth/btctl.py --self-test
  ```
  详细 AT 配置与排障见 [`host/bluetooth/Configuration.md`](../host/bluetooth/Configuration.md)。

---

## 7. STM32 协议与权限速查（固件执行，上位机仅展示结果码）

- 帧格式：`AA 55 VER TYPE DEV CMD SEQ LEN PAYLOAD... CRC8 0xED`，CRC-8 多项式 `0x07` 初值 `0`；Golden Ping（seq `0x2A`）= `AA 55 01 01 00 01 2A 00 0C ED`。详见 [`protocol.md`](protocol.md)。
- 响应首字节结果码：`0 OK`、`1 BAD_FRAME`、`2 UNKNOWN_CMD`、`3 BAD_PARAM`、`4 BUSY`、`5 NOT_ARMED`、`6 UNSUPPORTED`。

| 命令 | 非 Offboard | Offboard |
| :--- | :--- | :--- |
| `System.Stop`、`Chassis.Stop` | 接受；停车并 disarm | 接受；停车并 disarm（留在 Offboard） |
| `Ping/Status/SetTelemetry`、`Sonar.Read`、`Line.Read`、`IMU.ReadYaw` | 接受（只读） | 接受 |
| `SetPID/SetLevel`、`SetSpeedPID/SetClosedLoop/SetMaxPulses`、`Steering.*`（含 `0x04 Gimbal`）、`Sonar.SetServo`、`IMU.ResetYaw` | 仅 `Armed=false`；否则 `BUSY` | 接受 |
| `SetReady(true)` (arm) | 拒绝 `NOT_ARMED` | 接受 |
| `SetMode(rc/auto-line/auto-avoid)` | 仅 `Armed=false`；否则 `BUSY` | 接受并退出 Offboard + disarm |
| `Chassis.SetDrive/SetWheel` | 拒绝 `UNSUPPORTED` | 接受并锁存；超 `LinkTimeoutMs`（500ms）无新帧自动停车 |
