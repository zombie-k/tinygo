# host — 上位机与车端中枢架构指南

本目录包含 PC 端与树莓派端全部上位机工具，服务仓库内全部 4 套 STM32 固件（`akeman` / `arcade` / `tt` / `follow`）。

- **底层串口协议**：全工具共用 [`pkg/protocol`](../pkg/protocol)（`AA 55 ... CRC8 0xED`，最大 42 字节，单一真相源 `pkg/protocol/schema.json`）；
- **中继模式 UDP 协议**：共用 [`pkg/relay`](../pkg/relay)（Go）与 [`host/desktop/relay.py`](desktop/relay.py)（Python），实现经树莓派的 UDP 分片复用、控制权仲裁与同步 `Meta + JPEG` 媒体流；
- 更完整的协议细节与设计论证见 [`docs/host-architecture.md`](../docs/host-architecture.md)。

---

## 一、三种可插拔运行拓扑（模式 A / B / C）

所有上位机（`desktop`、`ioctl`、`gamepad`、`preview`）均采用**统一端点字符串**，无需修改业务流程即可在三种部署形态间无缝切换：

```mermaid
flowchart LR
  subgraph ModeA["模式 A：PC 直连 STM32（无树莓派）"]
    PC_A["PC 上位机\ndashboard_qt / ioctl / gamepad"] -- "serial:///dev/ttyUSB0\n或 /dev/rfcomm0" --> STM32_A["STM32"]
  end

  subgraph ModeC["模式 C：树莓派直连 STM32（树莓派是唯一主上位机）"]
    PI_C["树莓派 edge/agent\n(-listen '' 或无 PC 订阅)\n零 JPEG / 零 UDP 开销"] -- "serial:///dev/ttyUSB0" --> STM32_C["STM32"]
  end

  subgraph ModeB["模式 B：树莓派车端中枢 + PC 远程控制与渲染"]
    PC_B["PC 上位机\ndashboard_qt / ioctl / preview"] <-- "udp://<pi-ip>:9000\npkg/relay 单端口双工" --> PI_B["树莓派 edge/agent\n串口独占 + 仲裁 + 可选视觉插件"]
    PI_B -- "serial:///dev/ttyUSB0" --> STM32_B["STM32"]
  end
```

---

## 二、目录收口与职责一览（相同职责只留一份）

旧版重复实现（`host/gui/`、`host/pi4b/`、`host/desktop/{app.py,dashboard_py.py,web_server.py,web_ui.html}`）已统一归档至仓库根 `legacy/host/`。当前每个子目录职责唯一、互不重叠：

| 路径 | 语言 | 唯一职责 | 支持端点 |
| :--- | :--- | :--- | :--- |
| **`edge/agent/`** | Go | **树莓派唯一车端中枢**：模式 C 独立运行 & 模式 B 串口中继 + 可选视觉插件 + 控制权仲裁 | 串口 → STM32；UDP → PC |
| **`pkg/transport/`** | Go | **Go 侧纯统一传输层**（`edge/agent`/`ioctl`/`gamepad`/`preview` 共用），透明支持串口与 UDP 隧道 | `serial://` / `udp://` |
| **`host/desktop/`** | Python | **唯一原生 Qt 桌面上位机**（`dashboard_qt.py`）：驾驶/示波器/PID/Auto-Tune/**视觉实时渲染与树莓派调参** | `serial://` / `udp://` / `--demo` |
| **`host/ioctl/`** | Go | 单条命令 CLI：发一帧 REQ，打印响应结果码与载荷 | `serial://` / `udp://` |
| **`host/gamepad/`** | Go | Switch/Xbox 手柄 20 Hz 驱动小车 | `serial://` / `udp://` |
| **`host/bluetooth/`** | Python | 蓝牙工具 `btctl.py`：串口/AT 扫描、配置、rfcomm 绑定与 Ping 联调 | `/dev/rfcomm0` |

---

## 三、`pkg/relay` 中继模式 UDP 协议摘要

单 UDP 端口全双工复用，每片固定 **14 字节头**（`MTU <= 1200B`，避免 IP 分片）：

```text
Magic(0xCA 0xFE, 2B) | Ver(0x01, 1B) | Channel(1B) | FrameID(4B) | ChunkIdx(2B) | TotalChunks(2B) | PayloadLen(2B) | Payload
```

| Channel | 方向 | 载荷 | 说明 |
| :--- | :--- | :--- | :--- |
| `0x01 PROTO_TX` | PC → Pi | 原始 `pkg/protocol` 帧 (`AA 55 ... ED`) | 透传控制/调参指令，与直连串口完全同格式 |
| `0x02 PROTO_RX` | Pi → PC | 原始 `pkg/protocol` 帧 (`RSP`/`EVT`) | 原样回传 STM32 响应与 10Hz 遥测 |
| `0x03 AGENT_CMD` | PC → Pi | JSON 信令 | 订阅心跳、`set_owner`、`set_vision`（模式/Kp/Kd）、`reset_tracker` |
| `0x04 AGENT_RSP` | Pi → PC | JSON 状态 | 回显当前控制权、视觉插件状态与当前参数 |
| `0x05 MEDIA_FRAME` | Pi → PC | `[4B metaLen BE][JSON Meta][原始 JPEG]` | 遥测 + 控制指令 + 检测框/决策 + 图像同帧封装（零 Base64 膨胀） |

- **容错重组**：按 `(Channel, FrameID)` 填槽重组，乱序/重复安全，丢包超过 `250ms` 自动淘汰残帧，无需 `EndMarker`，绝不串帧或卡死。
- **按需推流**：PC 自动每 `1s` 发 `subscribe` 心跳，断联 `3.5s` 自动过期；无视频订阅者时树莓派跳过 JPEG 编码与发包。

---

## 四、`edge/agent`（树莓派边缘车端中枢）

`edge/agent` 独占树莓派连接 STM32 的串口，服务全部 4 套固件：

```bash
# 1) akeman / arcade / tt：纯串口中继 + 遥测转发（零 OpenCV/ORT 依赖）
go run ./edge/agent -port /dev/ttyUSB0 -listen :9000

# 2) follow 模式 C：树莓派作为唯一主上位机独立运行（不开网络端口，零 JPEG/UDP 开销）
go run -tags ort ./edge/agent \
  -port /dev/ttyUSB0 -listen "" \
  -vision -camera 0 -rotate 180 -track-mode gimbal \
  -model vision/models/ultraface/version-RFB-320.onnx

# 3) follow 模式 B：本地视觉闭环 + 向 PC 开放 UDP 控制/调参/图传
go run -tags ort ./edge/agent \
  -port /dev/ttyUSB0 -listen :9000 \
  -vision -camera 0 -rotate 180 -track-mode gimbal \
  -model vision/models/ultraface/version-RFB-320.onnx
```

**控制权仲裁规则**：
- **`STOP`（`System.Stop` / `Chassis.Stop`）永远最高优先**：PC 随时发急停立即中止本地视觉输出、切回 `owner=pc` 并转发给 STM32；
- **`owner=vision`**：树莓派本地 100ms 闭环控制 STM32（不受 Wi-Fi 延迟影响）；PC 可看实时画面、调 `Kp/Kd`、查状态；误发的运动写指令回 `RESULT_BUSY` 防打架；
- **`owner=pc`**：PC 的 `PROTO_TX` 指令直通 STM32，树莓派视觉仅做检测与图传、不下发动作。

---

## 五、`host/desktop`（唯一原生 Qt 桌面上位机）

`host/desktop/` 内部 7 个核心文件职责严格分离，零重叠：

| 文件 | 职责 |
| :--- | :--- |
| `protocol.py` | STM32 帧编解码与 CRC-8（由 `scripts/gen-protocol.py --check` 校验） |
| `relay.py` | 与 `pkg/relay` 对齐的 Python 中继 UDP 分片与 `MEDIA_FRAME` 编解码（零外部依赖） |
| `client.py` | 统一客户端 `CarClient`（`SerialClient` 别名）：透明收发 `serial://` 与 `udp://` |
| `autotune.py` | 速度环 FOPDT 辨识 + IMC + 闭环自动整定纯算法 |
| `ground_station.py` | 地面站核心引擎（无 GUI 依赖）：状态缓存、150ms 保活、Demo 仿真、日志/CSV |
| `dashboard_qt.py` | **原生 Qt 界面本体**（PyQt5/PySide6）：底盘态势 + **视觉与树莓派实时渲染** + 示波器 + PID/Auto-Tune + 日志 |
| `main.py` / `run.sh` | **统一薄启动入口**：无 Qt 环境可跑 `--self-test`/`--list-ports`，启动 GUI 时直接转调 `dashboard_qt.py` |

```bash
python3 host/desktop/main.py --demo                             # 离线仿真
python3 host/desktop/main.py --port /dev/ttyUSB0 --baud 115200  # 模式 A：PC 直连 STM32
python3 host/desktop/main.py --port udp://192.168.1.50:9000     # 模式 B：连树莓派 car-agent
python3 host/desktop/main.py --list-ports
python3 host/desktop/main.py --self-test
python3 -m unittest discover -s host/desktop -p 'test_*.py'
```

详细界面说明见 [`desktop/README.md`](desktop/README.md)。

---

## 六、`host/ioctl` 与 `host/gamepad`

两者底层均通过 `pkg/transport.Open` 接入，**同样支持直连串口与经树莓派 `udp://` 透传**：

```bash
# ioctl 单条命令
go run ./host/ioctl -port /dev/ttyUSB0 status
go run ./host/ioctl -port udp://192.168.1.50:9000 ping
go run ./host/ioctl -port udp://192.168.1.50:9000 stop
# 常用子命令：ping / status / mode offboard / arm 1 / drive 40 10 / wheel 30 -30 /
# pid / speedpid / closedloop / maxpulses / level / servo 0 90 / servo-pulse 0 1500 / sonar / stop

# gamepad 手柄 20Hz 驾驶（需先 Offboard+Arm）
go run ./host/gamepad -port /dev/rfcomm0
go run ./host/gamepad -port udp://192.168.1.50:9000
```

---

## 七、`host/bluetooth`（蓝牙配置工具）

```bash
python3 host/bluetooth/btctl.py doctor
python3 host/bluetooth/btctl.py at-scan --port /dev/ttyUSB0
python3 host/bluetooth/btctl.py bind --mac AA:BB:CC:DD:EE:FF --apply
python3 host/bluetooth/btctl.py link-test --port /dev/rfcomm0
python3 host/bluetooth/btctl.py --self-test
```

详细 AT 配置与排障见 [`bluetooth/Configuration.md`](bluetooth/Configuration.md)。

---

## 八、STM32 协议与权限速查（固件执行，host 只展示结果码）

- 帧格式：`AA 55 VER TYPE DEV CMD SEQ LEN PAYLOAD... CRC8 0xED`，CRC-8 多项式 `0x07` 初值 `0`，Golden Ping（seq `0x2A`）= `AA 55 01 01 00 01 2A 00 0C ED`。
- 响应首字节结果码：`0 OK`、`1 BAD_FRAME`、`2 UNKNOWN_CMD`、`3 BAD_PARAM`、`4 BUSY`、`5 NOT_ARMED`、`6 UNSUPPORTED`。

| 命令 | 非 Offboard | Offboard |
| :--- | :--- | :--- |
| `System.Stop`、`Chassis.Stop` | 接受；停车并 disarm | 接受；停车并 disarm（留在 Offboard） |
| `Ping/Status/SetTelemetry`、`Sonar.Read`、`Line.Read`、`IMU.ReadYaw` | 接受（只读） | 接受 |
| `SetPID/SetLevel`、`SetSpeedPID/SetClosedLoop/SetMaxPulses`、`Steering.*`（含 `0x04 Gimbal`）、`Sonar.SetServo`、`IMU.ResetYaw` | 仅 `Armed=false`；否则 `BUSY` | 接受 |
| `SetReady(true)` (arm) | 拒绝 `NOT_ARMED` | 接受 |
| `SetMode(rc/auto-line/auto-avoid)` | 仅 `Armed=false`；否则 `BUSY` | 接受并退出 Offboard + disarm |
| `Chassis.SetDrive/SetWheel` | 拒绝 `UNSUPPORTED` | 接受并锁存；超 `LinkTimeoutMs`（500ms）无新帧自动停车 |
