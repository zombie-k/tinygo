# host / scripts 中文注释审计报告

- 日期：2026-11-22
- 范围：`host/` 下 Go / Python 上位机与 `scripts/` 四个 shell 脚本
- 原则：只补中文注释/docstring，不改代码、常量、签名与行为；发现的问题仅记录

## 覆盖文件

| 文件 | 补充内容 |
|------|----------|
| `host/internal/link/link.go` | 包职责、帧格式/CRC、串口默认值、权限边界；模式常量、Conn、Open/Send/Request/Poll；全部帧构造器（SetDrive/SetWheel、SetPID ×1000、SetPulse µs、Status 布局）；CLI 子命令与参数范围；结果码/模式/flag 解读 |
| `host/ioctl/cmd.go` | 单帧 CLI 职责、默认端口/波特率/超时、退出码 0/1/2/3；先校验后开串口的理由；Status 解码与结果码打印 |
| `host/pi4b/main.go` | 树莓派交互台职责、`/dev/serial0` 默认值、命令循环、30ms 遥测轮询、退出码；printEvent 的字段单位 |
| `host/gamepad/joycon.go` | 20Hz 驱动前提（先 Link+arm）、50ms tick、每 tick 必发原因、500ms 超时兜底、退出发 Stop；轴编号/死区/mapping |
| `host/gui/protocol.py` | 模块 docstring（帧布局、上限、重同步、golden 帧）；CRC-8 金标；Frame/encode/decode；Decoder 增量缓冲与 AA/55 拆分；Telemetry `>BBbbHHHhhh` 16B、flags 位、单位 |
| `host/gui/ui.py` | 模块 docstring（数据流、权限前提、无响应匹配）；类与各方法 docstring；root.after 跨线程、目标线 0.6 换算等行内注释 |
| `host/gui/pid.py` | 同上；修正“int32”注释为 int16；DISARM 用 SetReady(0) 的理由；目标线换算 |
| `host/gui/simulator.py` | 文件头明确“历史/不兼容当前协议”，说明旧 9 字节帧与现行帧格式差异；类/方法 docstring |
| `host/bluetooth/aaa.py` | AT 暴力扫描用途、端口与前提；try_connect docstring |
| `host/bluetooth/check_bt.py` | AT 连通性诊断用途、常见波特率、HC-05 慢闪前提 |
| `host/bluetooth/config_bt.py` | HC-05 AT 配置流程（ROLE/UART/NAME/PSWD）、38400 AT 模式、改后断电重启 |
| `host/bluetooth/read_bt.py` | `/dev/rfcomm0` 原始十六进制抓包用途与绑定前提 |
| `host/bluetooth/term_bt.py` | AT 交互终端用途、自动追加 CRLF、后台接收线程 |
| `host/bluetooth/rfcomm0.sh` | 绑定用途、dev/channel 参数、先 release 再 bind 的原因、另一台车 MAC 注释 |
| `scripts/build-cars.sh` | 双车构建、Flash/RAM 预算、产物位置、`set -e` 顺序 |
| `scripts/test.sh` | 五段验证目的：gofmt、纯逻辑包、可主机测试驱动、host 构建、Python 协议测试 |
| `scripts/flash-akeman.sh` | SWD 烧录 AkeMan、一次只接一辆车、flash 先构建再下载 |
| `scripts/flash-arcade.sh` | 同上（Arcade） |

## 协议与 CLI 清单（已写入注释）

- 帧格式：`AA 55 VER TYPE DEV CMD SEQ LEN PAYLOAD... CRC8 TAIL(0xED)`；CRC-8 poly `0x07`、init `0`，覆盖 `VER..PAYLOAD`；`MAX_PAYLOAD=32`、`MAX_FRAME=42`。
- 请求/响应匹配：`TypeRsp` + `Dev` + `Cmd` + `Seq` 四项一致；事件帧（遥测/障碍）跳过。
- Golden：Ping seq `0x2A` → `AA 55 01 01 00 01 2A 00 0C ED`；CRC 金标 `"123456789" → 0xF4`。
- 权限模型：非 Link 只读 + Stop；调参（SetPID/SetLevel/舵机/IMU.ResetYaw）仅 disarmed 或 Link；驱动（SetDrive/SetWheel）仅 Link+armed；Link 锁存最后驱动，500ms 无新帧超时停车；Stop/模式切换/SetReady/离开 Link 清锁存；arm 仅 Link 内有效，SetReady(0) 任意状态有效。
- 载荷单位：驱动 int8×2（-100..100）；PID int16×3 大端且增益 ×1000；SetPulse 线上 u16 **µs**（固件内部 ×1000 转 ns）；Status `[result,mode,armed,level,flags]`；遥测 16B `>BBbbHHHhhh`，距离 `0xFFFF` 无效。
- ioctl/pi4b 子命令：`stop`、`ping`、`status`、`drive`、`wheel`、`mode`、`arm`、`pid`、`level`、`servo`、`servo-pulse`、`sonar`（pi4b 另有 `help`、`q|quit|exit`）。
- 结果码：`0 OK / 1 BAD_FRAME / 2 UNKNOWN_CMD / 3 BAD_PARAM / 4 BUSY / 5 NOT_ARMED / 6 UNSUPPORTED`；ioctl 非 OK 退出码 1。
- GUI 数据流：UI 线程编码请求（seq 自增、不等响应）→ read_loop 收字节 → Decoder 拆帧 → 仅处理 System.Telemetry → root.after 更新标签/波形。
- 脚本顺序：build-cars 先 AkeMan 后 Arcade；test.sh 依次 gofmt → 纯包测试 → 驱动测试 → host 构建 → Python 测试；flash 由 tinygo 先构建再 SWD 下载。

## 发现的问题（仅报告，未改代码）

1. `host/gamepad/joycon.go`：原注释 `lastThrottle, lastTurn = 1, 1 // force the first frame` 不准确——驱动帧本来就是每个 50ms tick 都发送，初值只影响状态日志是否在首轮打印。注释已按实际行为改写。
2. `host/gui/pid.py`：原注释称 PID 增益“转为 int32 (x1000)”，实际 `struct.pack('>hhh')` 是三个 int16。注释已修正（代码本来就正确）。
3. `host/gui/ui.py`、`host/gui/pid.py`：GUI 没有进入 Link/arm 的按钮，也不匹配/显示响应结果码。因此 `SetWheel` 在未 Link+armed 时会被固件拒绝而界面无提示，电机不动；调参命令被 BUSY 拒绝时同样不可见。已在文件头注明前提，功能未改。
4. `host/gui/simulator.py`：发送旧 9 字节帧 `AA 55 LX LY RX RY BTN1 BTN2 0xCC`，当前固件按新帧格式会判为坏帧。文件已标注“历史/不兼容当前协议”。
5. `host/bluetooth/check_bt.py`：`PORT` 连续赋值 `/dev/ttyUSB1` 后又赋 `/dev/ttyUSB0`，前一行是死赋值；`host/bluetooth/term_bt.py` 的 `SERIAL_PORT` 同样重复赋值。属历史脚本瑕疵，未改。
6. `host/gui/protocol.py`：原 docstring 用 `N+1`/`N+2` 标 CRC/TAIL，偏移含义不够明确；已改写为 `8+LEN` 与 `9+LEN`，代码未动。
7. `host/gui/ui.py`：速度滑杆每次回调都立即发一帧 `SetWheel`，拖动时可能产生较高帧率，没有节流；当前固件可承受，仅记录。
8. `host/internal/link/link.go`：`DecodeStatus` 只校验长度与结果码，不校验 `Cmd`；现有调用方都先检查 `Cmd == CmdSystemStatus`，暂无问题，仅记录。

## 验证结果

```
gofmt -l host                         # 无输出
go build ./host/ioctl ./host/pi4b ./host/gamepad   # 通过
python3 -m py_compile <全部改动的 .py> # 通过
python3 -m unittest discover -s host/gui -p 'test_*.py'
  Ran 18 tests ... OK
bash -n scripts/*.sh host/bluetooth/rfcomm0.sh     # 通过
```

另用 AST 对比（忽略 docstring）逐一确认 9 个 Python 文件改动前后语法树一致；Go/shell 的 diff 仅含注释与 gofmt 对齐空白。
