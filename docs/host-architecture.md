# 上位机可插拔三层架构与 `pkg/relay` 中继协议设计

> **Canonical 设计文档** — 描述 `pkg/{protocol,relay,transport}`、`edge/agent`、`host/desktop` 的统一传输架构、三种运行拓扑、控制权仲裁与目录收口职责。

---

## 1. 设计目标与三种可插拔拓扑

本仓库服务 2 套全功能 STM32 固件（`akeman` / `arcade`，视觉跟随回归为任意车型的 `MODE_OFFBOARD + CAP_GIMBAL`）。所有上位机工具通过**统一端点字符串**屏蔽底层传输介质，使上位机可像外设一样“即插即拔”，在三种部署形态间无缝切换，且业务流程完全一致：

```mermaid
flowchart LR
  subgraph ModeA["模式 A：PC 直连 STM32（无树莓派）"]
    PC_A["PC 上位机\ndashboard_qt / ioctl / gamepad"] -- "serial:///dev/ttyUSB0\n或 /dev/rfcomm0" --> STM32_A["STM32\nakeman / arcade"]
  end

  subgraph ModeC["模式 C：树莓派直连 STM32（树莓派是唯一主上位机）"]
    PI_C["树莓派 edge/agent\n(-listen '' 或无 PC 订阅)\n零 JPEG / 零 UDP 开销"] -- "serial:///dev/ttyUSB0" --> STM32_C["STM32\nakeman / arcade"]
  end

  subgraph ModeB["模式 B：树莓派车端中枢 + PC 远程控制与渲染"]
    PC_B["PC 上位机\ndashboard_qt / ioctl / gamepad"] <-- "udp://<pi-ip>:9000\npkg/relay 单端口双工" --> PI_B["树莓派 edge/agent\n串口独占 + 控制权仲裁 + 可选视觉插件"]
    PI_B -- "serial:///dev/ttyUSB0" --> STM32_B["STM32\nakeman / arcade"]
  end
```

### 关键特性
- **模式 A（PC 直连）**：PC 传 `--port /dev/ttyUSB0` 或 `/dev/rfcomm0` 直接读写 `pkg/protocol` 帧。
- **模式 C（树莓派独立主上位机）**：树莓派运行 `edge/agent`（`-listen ""` 或无人订阅时），直接独占 STM32 串口并运行本地视觉跟随闭环；**无 PC 订阅者时跳过 JPEG 编码与 UDP 发包，零额外开销**。
- **模式 B（PC 经树莓派接入）**：PC 只需把端点改为 `--port udp://<树莓派IP>:9000`，即可透明获得：
  1. 原样透传的 STM32 协议控制、调参、10Hz 遥测与示波器曲线；
  2. 同步打包的实时摄像头画面 + 按形态分流的叠加渲染（纯图传 `STREAM` / 仅检测 `DETECT` / 视觉追踪 `TRACK`）；
  3. 在 Qt 视觉页一键热切三态（`STREAM` / `DETECT` / `TRACK`）及在线调节 `Yaw/Pitch Kp/Kd`。

---

## 2. 中继模式 UDP 协议：`pkg/relay`

`pkg/relay`（Go）与 `host/desktop/relay.py`（Python）实现完全一致的二进制规范，**仅依赖标准库，零 OpenCV/GUI 耦合，服务两套固件的中继模式**。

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
| `0x03` | `AGENT_CMD` | PC → Pi | UTF-8 JSON | 订阅心跳、切换三态视觉形态（`set_vision.vision_mode`）/控制权、在线调 `Kp/Kd`、复位跟踪器 |
| `0x04` | `AGENT_RSP` | Pi → PC | UTF-8 JSON | 车端中枢状态（`owner`、`has_vision`、`has_detector`、`vision_mode`）与视觉参数回显 |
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
- `ioctl`/`gamepad` 默认 `want_video=false`（只收轻量 `PROTO_RX`，零视频带宽）；`dashboard_qt.py` 自动设 `want_video=true`（含 5 点/17 点关键点叠加渲染）；
- 树莓派记录来包地址，若 `3.5s` 未收到心跳自动过期删除；所有视频订阅者退出后：`STREAM` 跳过 JPEG 编码、`DETECT` 同时跳过 ONNX 推理与 JPEG 编码、`TRACK` 保持本地闭环控车并跳过 JPEG 编码（模式 C 零视频开销）。

---

## 3. 车端唯一中枢 `edge/agent` 与控制权仲裁

`edge/agent` 位于顶层 `edge/`（与 `firmware/`、`host/` 构成下位机 / 边缘端 / PC 上位机三层对称结构），以可选编译标签 `-tags ort` 挂载视觉插件，并通过 `-vision-mode`（`off` / `stream` / `detect` / `track`，旧参数 `-vision` 等价于 `-vision-mode track`）解耦“图传 / 检测 / 追踪”三态：
- **普通构建（`go build ./edge/agent`）**：零 OpenCV/ORT 依赖，服务 `akeman` / `arcade` 的纯串口中继与遥测广播（`vision_mode=off`）；
- **视觉构建（`go build -tags ort ./edge/agent`）**：挂载 `vision/capture`（`FrameSlot` 三缓冲）+ 按需惰性加载 `vision/detect`（YOLO/UltraFace/YuNet/SCRFD/YOLO26-Pose）+ `vision/follow`（连续时间速度型 PD）；以 `-vision-mode stream` 启动且未显式传 `-model`（或传 `-model ""`）且默认权重不存在时，优雅降级为纯图传（`has_detector=false`，零 ORT 内存开销）。

状态机在 `Hub.ownerMu` 内维持唯一不变量：**`vision_mode == "track"` ⟺ `owner == "vision"`**；`off` / `stream` / `detect` 均保持 `owner == "pc"` 且启动/退出阶段对 STM32 零发包。

```mermaid
stateDiagram-v2
  [*] --> OffOrStreamDetect: off / stream / detect 启动 (OwnerPC，零串口握手)
  [*] --> Track: -vision 或 -vision-mode track 启动 (OwnerVision)

  Track --> OffOrStreamDetect: 主动切 stream/detect 或 set_owner=pc\n有序退权 Drive(0,0) -> Arm(false) -> Mode(RC)
  Track --> OffOrStreamDetect: PC 急停 STOP / PS2 打断或遥测丢失\n降级到 detect，被动打断绝不发 Mode(RC)
  OffOrStreamDetect --> Track: set_vision(vision_mode=track) 或 set_owner=vision\n(要求 has_detector=true)

  state Track {
    [*] --> VisionClosedLoop: 树莓派本地 100ms 控 STM32\n白名单放行只读查询，其余写命令回 BUSY\nFail-Closed 遥测看门狗 + 串口连错 10 次退出
  }
  state OffOrStreamDetect {
    [*] --> PCRelay: OwnerPC：PC PROTO_TX 与 PS2 直控 STM32\nstream 仅图传 / detect 图传+检测，均不控车
  }
```

### 安全边界
1. **急停绝对最高优先与有序退权**：
   - 无论 `DEV_SYSTEM/CMD_SYSTEM_STOP` 还是 `DEV_CHASSIS/CMD_CHASSIS_STOP`，一旦到达立即将控制权切回 `OwnerPC`（`track` 降级为 `detect`）并转发给 STM32，且视频流 0 中断、绝不自动复抢。
   - **主动退权**：从 `track` 主动切回 `stream` / `detect`（或 `set_owner=pc`）时，顺序发送 `Drive(0,0)` → `Arm(false)` → `Mode(RC)`（15ms 间隔），立即撤防回 `MODE_RC` 且不锁存 `FAILSAFE`（保留 PS2 十字键云台立即可用）。
   - **被动打断**：PS2 SELECT 急停或 PS2 切入 `AUTO_AVOID` / `AUTO_LINE` 触发 `dropVisionToPC` 降级到 `detect` 时，**严禁下发 `Mode(RC)`**（以免覆盖操作员切入的新模式）；进程退出也仅在 `OwnerVision` 态下发 `OffboardStopFrames`。
2. **闭环零网络抖动与视频分片让路**：在 `OwnerVision` 模式下，视觉控制闭环跑在树莓派本地直连 STM32；`ChanMediaFrame` 大 JPEG 分片按 8 包节拍释放 `udpMu` 并短休眠（250µs），避免阻塞遥测与急停 RSP。
3. **白名单仲裁与 Fail-Closed 看护**：`OwnerVision` 下仅白名单放行明确只读请求（`Ping`/`Status`/`Sonar.Read`/`Line.Read`/`IMU.ReadYaw`），一切运动、舵机与调参写命令（含 `SetClosedLoop`/`SetMaxPulses`/`SetTelemetry`）均返回 `RESULT_BUSY`；宽限期后若从未收到遥测、遥测超时或 STM32 退出 Offboard+Armed，严格 Fail-Closed 交还控制权给 `OwnerPC`；连续 10 次串口错误主动退出 `Hub.Run` 供上层重启重连。
4. **桌面端无锁护送、错误上报与三态同步**：`host/desktop/client.py` 拆分 `_lock`/`_tx_lock`、引入 `_conn_gen` 并在收到 `AgentRsp{ok:false}` 时向事件队列上报错误日志；`ground_station.py` 用 `_tx_lock` 串行化驾驶、150ms 保活与 `emergency_stop()`；Qt 视觉页三态按钮持续以服务端 `vision_mode` / `has_detector` 快照为权威高亮与置灰依据；`autotune.py` 在 UDP 模式下连接即下发 `OP_SET_OWNER: pc`。

---

## 4. `host/` 目录收口与职责一览（相同职责只留一份）

旧版重复实现（`host/gui/`、`host/pi4b/`、`host/desktop/{app.py,dashboard_py.py,web_server.py,web_ui.html}`）已统一归档至 `legacy/host/`。当前生产目录每个模块职责唯一、互不重叠：

| 路径 | 语言 | 唯一职责 | 支持端点 |
| :--- | :--- | :--- | :--- |
| **`pkg/protocol/`** | Go | STM32 底层串口帧、命令、枚举、24B 遥测与全部请求帧构造单一真相源（`schema.json`） | — |
| **`pkg/relay/`** | Go | 跨固件中继模式 UDP 14B 分片重组、多通道复用、`MEDIA_FRAME` 与中枢信令 | `udp://` |
| **`pkg/transport/`** | Go | Go 侧纯统一传输层（含 `ParseEndpoint`，供 `edge/agent`、`host/{ioctl,gamepad}` 共用） | `serial://` / `udp://` |
| **`edge/agent/`** | Go | 树莓派边缘车端中枢（模式 C 独立运行 & 模式 B 中继+视觉插件） | 串口 → STM32；UDP → PC |
| **`host/ioctl/`** | Go | 单命令 CLI 调试工具 | `serial://` / `udp://` |
| **`host/gamepad/`** | Go | Switch/Xbox 手柄 20Hz 驾驶工具 | `serial://` / `udp://` |
| **`host/bluetooth/`** | Python | HC-05 蓝牙扫描/AT 配置/rfcomm 绑定（`btctl.py`） | 串口 / Bluetooth |
| **`host/desktop/`** | Python | **唯一原生 Qt 桌面上位机**（见下表核心模块） | `serial://` / `udp://` / `--demo` |

### `host/desktop/` 内部核心模块职责

| 文件 | 职责 |
| :--- | :--- |
| `protocol_gen.py` | 由 `scripts/gen-protocol.py --generate` 从 `pkg/protocol/schema.json` 自动生成的协议常量 |
| `protocol.py` | STM32 帧编解码、CRC-8 与 24B/16B 遥测解析（导入 `protocol_gen.py`，经 `--check` 校验一致） |
| `relay.py` | 与 `pkg/relay` 对齐的 Python 中继 UDP 分片与 `MEDIA_FRAME` 编解码（零外部依赖） |
| `client.py` | 统一客户端 `CarClient`（`SerialClient` 别名）：透明收发 `serial://` 与 `udp://` |
| `demo_sim.py` | 离线 `--demo` 差速物理、超声/循迹与二维云台仿真模型 |
| `autotune.py` | 速度环 FOPDT 辨识 + IMC + 闭环自动整定纯算法 |
| `ground_station.py` | 地面站核心引擎（无 GUI 依赖）：状态缓存、150ms 保活、Demo 仿真、日志/CSV |
| `ui/{qt_compat,styles,widgets,tabs}.py` | PyQt5/PySide6 兼容层、权限/能力/视觉状态推导、4 个 `QPainter` 画布与右侧 4-Tab 混入 |
| `dashboard_qt.py` | **唯一原生 Qt 界面**（PyQt5/PySide6）：自适应主视口（FPV/底盘态势/分屏）+ 驾驶/云台/示波器/PID/Auto-Tune/日志 |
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
# 1) 纯中继（无需 OpenCV/ORT）：
go run ./edge/agent -port /dev/ttyUSB0 -listen :9000

# 2) 无模型纯图传（不加载 ONNX，小车留在 MODE_RC，PS2/PC 自由控车）：
go run -tags ort ./edge/agent \
  -port /dev/ttyUSB0 -listen :9000 -vision-mode stream -model "" -camera 0 -rotate 180

# 3) 图传+检测不控车（边手操/避障/循迹边看检测框，支持 PC 热切到 TRACK）：
go run -tags ort ./edge/agent \
  -port /dev/ttyUSB0 -listen :9000 -vision-mode detect -camera 0 -rotate 180 \
  -model vision/models/ultraface/version-RFB-320.onnx

# 4) 启动即视觉追踪控车（-vision-mode track 与旧参数 -vision 等价）：
go run -tags ort ./edge/agent \
  -port /dev/ttyUSB0 -listen :9000 \
  -vision-mode track -camera 0 -rotate 180 -track-mode gimbal \
  -model vision/models/ultraface/version-RFB-320.onnx

# 5) 树莓派 CSI 摄像头（IMX219 / OV5647）原生 rpicam-vid YUV420 采图 + 透传硬件 ISP 参数（免 libcamerify）：
go run -tags ort ./edge/agent \
  -port /dev/serial0 -listen :9000 \
  -vision-mode track -track-mode gimbal \
  -camera-backend rpicam -camera 0 -rotate 180 \
  -rpicam-width 640 -rpicam-height 480 -rpicam-fps 30 \
  -rpicam-args "--ev 0.8 --metering spot" \
  -model vision/models/yunet/face_detection_yunet_2026may.onnx
```

**PC 侧（任选以下工具，流程与直连串口完全一致）**：
```bash
# 1) 原生 Qt 地面站（实时渲染画面 + 5/17 关键点骨架、切三态/控制权、调 Kp/Kd、控底盘与示波器）
python3 host/desktop/main.py --port udp://<树莓派IP>:9000

# 2) 命令行单条指令 / 手柄（自动走 UDP 透传）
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
