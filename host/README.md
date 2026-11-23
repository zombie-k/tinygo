# host — 上位机工具

本目录是 PC / 树莓派侧工具。所有工具都与固件共用
[`pkg/protocol`](../pkg/protocol) 帧格式（`AA 55 ... CRC8 0xED`，最大 42
字节）。旧的 ioctrl 协议已退出主路径，host 下任何工具都不得再导入它。

## 工具一览

| 路径 | 用途 | 默认串口 |
|------|------|----------|
| `ioctl/` | 单条命令 CLI：发一帧 REQ，打印响应结果码/载荷 | `/dev/rfcomm0` |
| `pi4b/` | 树莓派交互控制台，同一帧格式 | `/dev/serial0` |
| `gui/protocol.py` | Python 版帧编解码 + 遥测解析（`crc8` / `encode_frame` / `decode_frame` / `Telemetry`） | — |
| `gui/ui.py`、`gui/pid.py` | Tk 调参 GUI：Link+Arm 一键/单独 Arm/STOP、循迹 PID + 编码器速度环调参、结果码显示，经 `protocol.py` 收发 | `/dev/rfcomm0` |
| `gui/simulator.py` | 历史 9 字节 PS2 模拟器演示（旧帧，不兼容当前协议；仅存档） | — |
| `gamepad/` | 手柄（Switch/Xbox）经蓝牙驱动小车，20 Hz 发 `Chassis.SetDrive` | `/dev/rfcomm0` |
| `bluetooth/` | HC-05 配置脚本与 `rfcomm bind` 辅助（纯脚本，协议无关） | — |

## 协议要点

```
AA 55 VER TYPE DEV CMD SEQ LEN PAYLOAD... CRC8 TAIL(0xED)
```

- CRC8：多项式 `0x07`、初值 `0`，覆盖 `VER..PAYLOAD`；`crc8("123456789") = 0xF4`。
- Golden 帧：`System.Ping`、seq `0x2A` → `AA 55 01 01 00 01 2A 00 0C ED`。
- 响应载荷首字节为结果码：`0 OK`、`1 BAD_FRAME`、`2 UNKNOWN_CMD`、
  `3 BAD_PARAM`、`4 BUSY`、`5 NOT_ARMED`、`6 UNSUPPORTED`。
- `host/internal/link` 的 `Conn.Poll/Request` 会把同一次串口 Read 解出的
  多余帧放入 pending 队列（上限 32，满时丢最旧），下次调用先取队列；
  遥测/其他响应不会因一次只取一帧而丢失。
- 固件侧车型能力先于权限：Arcade 的 `Steering.*` 与 `IMU.ResetYaw`
  返回 `UNSUPPORTED`；PID/速度环增益须在 `0..10000`（×1000）。
- 速度环命令：`Chassis.SetSpeedPID(0x05)`（3×i16，×1000）、
  `SetClosedLoop(0x06)`（0/1）、`SetMaxPulses(0x07)`（2×u16，>0）；
  权限与 `SetPID` 相同（未武装或 Link）。
- **Link 心跳只由** `Chassis.SetDrive/SetWheel`（格式正确即刷新，**含被权限
  拒绝的帧**）、`System.SetMode(Link)`、`System.SetReady(true)` 刷新；
  `Ping/Status/SetTelemetry` 与调参帧只应答，**不保活**。超时同样作用于
  disarmed Link（默认 500ms），所以进入 Link 后应在 500ms 内 arm；GUI 的
  **Link+Arm** 一次点击背靠背发送两帧，避免落入该窗口。
- `System.GetStatus` 的 flags bit4 是**车型能力** `HasIMU`，host `status`
  输出渲染为 `imu_cap`；遥测 flags bit4 才是 IMU 健康，输出仍为 `imu`。
- 遥测为 `EVT System.Telemetry` 的 16 字节载荷（见
  `pkg/protocol/telemetry.go` / `host/gui/protocol.py`）。

## host/ioctl

```bash
go build -o /tmp/ioctl ./host/ioctl
/tmp/ioctl -port /dev/rfcomm0 ping
/tmp/ioctl -port /dev/rfcomm0 status
/tmp/ioctl -port /dev/rfcomm0 mode link
/tmp/ioctl -port /dev/rfcomm0 arm 1
/tmp/ioctl -port /dev/rfcomm0 drive 40 10
/tmp/ioctl -port /dev/rfcomm0 wheel 30 -30
/tmp/ioctl -port /dev/rfcomm0 pid 300 0 0        # 循迹 PID，增益 ×1000，0..10000
/tmp/ioctl -port /dev/rfcomm0 speedpid 500 800 0 # 编码器速度环 PID
/tmp/ioctl -port /dev/rfcomm0 closedloop 1       # 1=闭环，0=开环直通
/tmp/ioctl -port /dev/rfcomm0 maxpulses 370 370  # 左右满速 50ms 脉冲数
/tmp/ioctl -port /dev/rfcomm0 level 50
/tmp/ioctl -port /dev/rfcomm0 servo 0 90         # ch0 转向舵机，ch1 声波舵机
/tmp/ioctl -port /dev/rfcomm0 servo-pulse 0 1500 # 脉宽单位：微秒
/tmp/ioctl -port /dev/rfcomm0 sonar
/tmp/ioctl -port /dev/rfcomm0 stop
```

- `-port` 默认 `/dev/rfcomm0`，`-baud` 默认 `115200`，
  `-timeout` 默认 `1.5s`。
- 成功（结果码 `OK`）退出码 `0`，固件返回非 `OK` 退出码 `1`，
  参数错误 `2`，串口/超时 `3`。
- `status` 额外打印 `mode/armed/level/flags` 的解读；Status 的 bit4 是能力
  位，显示为 `imu_cap`（遥测同名位 `imu` 才是 IMU 健康）。
- `mode link` 与 `arm 1` 是两条独立进程；因 disarmed Link 也会在默认
  500ms 后超时，两步需连续执行。更稳妥的是用 GUI 的 Link+Arm 一键。
- `servo <ch>`：`0` = `Steering.SetAngle`，`1` = `Sonar.SetServoAngle`。
- `servo-pulse <ch> <us>`：仅 `ch 0`（`Steering.SetPulse`），**线上单位是微秒
  (µs)**；固件内部再换算成 ns。

## host/pi4b

```bash
go build -o /tmp/pi4b ./host/pi4b
/tmp/pi4b                 # 默认 /dev/serial0, 115200
/tmp/pi4b -port /dev/ttyUSB0
```

交互命令与 `ioctl` 相同（`drive`、`wheel`、`stop`、`mode`、`arm`、`pid`、
`speedpid`、`closedloop`、`maxpulses`、`level`、`servo`、`servo-pulse`、
`sonar`、`status`、`ping`），另有 `help` 与 `q`/`quit`/`exit`。每条命令后
会把刚到达的遥测事件打印成一行；没有持续后台接收。

## host/gui

```bash
pip install pyserial matplotlib   # GUI 运行依赖；测试不需要
python3 host/gui/ui.py            # 或 python3 host/gui/pid.py
python3 -m unittest discover -s host/gui -p 'test_*.py'
```

`protocol.py` 与 Go 端逐字节一致；`test_protocol.py`（23 项）断言 golden
帧、CRC8 金标向量、遥测往返与速度环载荷。`ui.py`/`pid.py` 已删除旧的
22 字节自定义帧，遥测经 `Decoder` + `Telemetry` 解析，命令包括
`Chassis.SetPID/SetWheel`、`SetSpeedPID/SetClosedLoop/SetMaxPulses`、
`System.Stop`、`Steering.SetAngle`、`Sonar.SetServoAngle`。GUI 的
“Encoder Speed Loop” 区可调速度环 PID、闭/开环与左右 `MaxPulses`。
`simulator.py` 是历史 9 字节 PS2 演示帧，仅存档参考，不兼容当前协议。

`ui.py`/`pid.py` 顶部提供 **Link+Arm** 一键按钮：一次点击背靠背发送
`System.SetMode(MODE_LINK)` 与 `System.SetReady(1)`，避免 disarmed Link 的
`LinkTimeoutMs`（默认 500ms）超时窗口；单独的 **Arm** 按钮用于 Stop 后重新
武装（Link 保持）。STOP（`System.Stop`）任何状态都可用，并会停车 disarm。
响应帧首字节的结果码显示在连接栏的 `Result:` 标签上（只展示最新一条，不做
请求/响应匹配，也不需要等待响应）。PID/舵机等调参命令在 disarm **或 Link**
时被接受，被拒绝时同样通过结果码可见（权限表见下）。

## host/gamepad

`gamepad` 保留了手柄依赖（`github.com/simulatedsimian/joystick`），已改用
`pkg/protocol` 并每 50ms 发一帧 `Chassis.SetDrive`（即使摇杆不动也发，因此
能持续刷新 Link 心跳）。使用前需先进入 Link 并 arm；两条 ioctl 命令需在
500ms 内连续执行（或用 GUI 的 Link+Arm 一键）：

```bash
/tmp/ioctl -port /dev/rfcomm0 mode link
/tmp/ioctl -port /dev/rfcomm0 arm 1
go run ./host/gamepad -port /dev/rfcomm0
```

手柄退出时发送 `System.Stop`；若蓝牙掉线，固件 500ms Link 超时也会停车。

## 蓝牙串口

HC-05 配置见 `bluetooth/Configuration.md`。绑定串口：

```bash
sudo ./host/bluetooth/rfcomm0.sh   # rfcomm release/bind 0 <MAC> 1
```

之后 `ioctl` / GUI / 手柄默认使用 `/dev/rfcomm0`；树莓派 GPIO UART 用
`/dev/serial0`（`pi4b` 默认）。

## 命令权限（固件执行，host 只负责展示结果码）

| 命令 | 非 Link | Link |
|------|---------|------|
| `System.Stop`、`Chassis.Stop` | 接受；停车并 disarm | 接受；停车并 disarm（留在 Link，可重新 arm） |
| `Ping/Status/SetTelemetry`、`Sonar.Read`、`Tracker.Read`、`IMU.ReadYaw` | 接受（只读） | 接受 |
| `SetPID/SetLevel`、`SetSpeedPID/SetClosedLoop/SetMaxPulses`、`Steering.*`、`Sonar.SetServo`、`IMU.ResetYaw` | 仅 `Armed=false`；否则 `BUSY` | 接受 |
| `SetReady(true)` (arm) | 拒绝 `NOT_ARMED`（PS2 用 START arm） | 接受 |
| `SetMode(manual/tracker/auto)` | 仅 `Armed=false`；否则 `BUSY` | 接受并退出 Link + disarm |
| `SetMode(link)` | 需固件允许 Link（默认允许） | — |
| `Chassis.SetDrive/SetWheel` | 拒绝 `UNSUPPORTED`（只能走 Link） | 接受并锁存最后驱动；超过 `LinkTimeoutMs`（默认 500ms）无新帧则超时停车 |
| `System.Reset` | `UNSUPPORTED`（本版不实现） | 同左 |

即：**非 Link 只读 + 急停；调参在 disarm 或 Link 时允许；驱动只允许在
Link 且 armed（固件锁存最后一条驱动到 `LinkTimeoutMs` 默认 500ms
超时/Stop/模式切换）。** 急停结果码永远是 `OK`，即使其他命令被拒绝。
Link 心跳只由 Drive/Wheel、`SetMode(Link)`、`SetReady(true)` 刷新，`Ping/
Status/调参`不保活；超时对 disarmed Link 同样生效。Arcade 无转向舵机/IMU，
`Steering.*`/`IMU.ResetYaw` 返回 `UNSUPPORTED`；`SetPID` 与
`SetSpeedPID` 每项增益须在 `0..10000`（×1000），`SetMaxPulses` 必须 >0，
越界 `BAD_PARAM`。速度环默认开启，首次标定请先 `closedloop 0` 或架起
车轮；`MaxPulses` 未实测前不得声称速度稳定。
