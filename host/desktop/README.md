# host/desktop — TinyGo STM32 双车 Tkinter 上位机

本目录是 canonical 上位机（替代 `host/gui` 的历史分散脚本），按
`firmware/internal/comm` 与 `pkg/protocol` 的**当前 v1 协议**实现。依赖：
`tkinter`（Python 系统包）、`pyserial`、`matplotlib`。

## 安装依赖

```bash
python3 -m pip install -r host/desktop/requirements.txt
# Debian/Ubuntu 若缺少 tkinter：
sudo apt install python3-tk
```

> PyPI 上还有一个无关的 `serial` 序列化库。若 `import serial` 成功但
> `serial.tools` 不存在，请卸载它并安装 `pyserial`。

## 运行

```bash
# 自动列出串口并打开 GUI
python3 host/desktop/main.py

# 指定串口/波特率
python3 host/desktop/main.py --port /dev/rfcomm0 --baud 115200

# 列出串口
python3 host/desktop/main.py --list-ports

# 协议自检（无需显示器/硬件）
python3 host/desktop/main.py --self-test
```

Linux 蓝牙串口通常为 `/dev/rfcomm0`。推荐用统一蓝牙工具扫描/配置/绑定：

```bash
python3 host/bluetooth/btctl.py --help
python3 host/bluetooth/btctl.py ports
python3 host/bluetooth/btctl.py at-scan --port /dev/ttyUSB0
python3 host/bluetooth/btctl.py configure --port /dev/ttyUSB0 --apply
python3 host/bluetooth/btctl.py bind --mac AA:BB:CC:DD:EE:FF --apply
python3 host/bluetooth/btctl.py link-test --port /dev/rfcomm0
```

Windows 串口为 `COMx`，在界面中刷新选择即可。

## 界面

- **连接**：串口选择/刷新、115200、连接状态、TX/RX/ERR 统计。
- **状态**：模式、Armed、PS2、Link、距离、实际轮速（counts/s）、偏航、
  五路循迹掩码。
- **驾驶**：
  - 油门/转向（-100..100）、左右轮独立测试、Level；
  - “启用 UART 驾驶”显式进入 Link，并每 150ms 续期；
  - 普通驾驶用 `SetDrive`，轮速模式用 `SetWheel`（闭环标定）；
  - 模式按钮 Manual/Tracker/Auto（仅 AkeMan）/Link，Armed ON/OFF，停止；
  - 键盘 W/S/A/D，空格急停。
- **调参**：
  - 循迹 PID（`SetPID`，默认 300/0/800，0..10000）；
  - 速度环 PID（`SetSpeedPID`，默认 500/800/0，0..10000）；
  - 编码器闭环开关、左右最大脉冲（`SetMaxPulses`，>0）；
  - 遥测开/关（固件固定 100ms）、Ping、读取状态、软复位、ResetYaw。
- **舵机/传感器**：固定 PCA9685 ch0 转向角度/脉宽/回中；声呐云台角度；
  请求距离/循迹/偏航。固件的这三个 Read 命令**只回结果码**，实时值由
  100ms 遥测刷新。
- **监视/日志**：TX/RX 帧、结果码、遥测；保存日志；CSV 记录。
- **曲线**：速度 L/R、距离、偏航滚动曲线；暂停/清空。

## 与固件的协议对应

| 项 | 本上位机行为 |
|----|--------------|
| 帧格式 | `AA 55 VER TYPE DEV CMD SEQ LEN PAYLOAD CRC8 ED`，最大 42B |
| `System.SetReady` | `0x11`，载荷 1 字节 0/1 |
| `System.SetTelemetry` | `0x12`，载荷 1 字节 0/1（开/关 100ms 遥测） |
| `Chassis.SetPID/SetSpeedPID` | 3×i16 大端，增益 ×1000，范围 0..10000 |
| `Chassis.SetClosedLoop/SetMaxPulses` | 1 字节 0/1；2×u16 大端，>0 |
| `Steering.SetAngle/SetPulse/Center` | **载荷无通道字节**；固定 ch0；Arcade 返回 `UNSUPPORTED` |
| `Sonar.SetServoAngle` | 固定 ch1，1 字节角度 |
| `Sonar.Read`/`Tracker.Read`/`IMU.ReadYaw` | 仅结果码，实时值看遥测 |
| `System.Status` | 5 字节 `[result, mode, armed, level, flags]`；bit4 是 `HasIMU` 能力 |
| 遥测 | 16B；bit0 armed、bit7 failsafe；encL/encR 为 counts/s |

## 安全与协议约定

- UART 驾驶必须显式进入 **Link**（`SetMode(3)` + `SetReady(1)`），之后每 150ms
  发送 `SetDrive`/`SetWheel`；固件 Link 超时为 500ms。
- 收到 `ResultNotArmed`、遥测模式离开 Link、断线或急停时，上位机自动退出
  UART 驾驶并发送 `Chassis.Stop`，不会覆盖 PS2 接管。
- 红色急停随时可用；未连接时只清空界面并提示。
- 调参/舵机/传感器命令立即生效，但**只影响当前开机周期**；掉电恢复固件
  `config.go` 默认值。需要固化请改配置并重新编译。
- 闭环默认开启且参数未标定；首次闭环测试请架起车轮，先 `closedloop 0`
  标定方向和 `maxpulses`，再开启闭环（见 `docs/known-limitations.md`）。

## 文件

| 文件 | 作用 |
|---|---|
| `protocol.py` | v1 编解码、CRC-8、流式解析、遥测 |
| `client.py` | pyserial 连接、读线程、事件队列、发送/序号/统计 |
| `app.py` | Tkinter 界面与业务逻辑 |
| `main.py` | 入口、`--self-test`、`--list-ports` |
| `requirements.txt` | `pyserial`/`matplotlib` 依赖 |

旧版 `host/gui` 保留为历史参考（不再新增功能）；新功能只改本目录。
`host/bluetooth` 负责 HC-05 的扫描、AT 配置、rfcomm 绑定与链路测试。

## 已知限制

- 与固件一致：无硬件看门狗；Arcade 无红外/Auto；MPU 无在线检测；实车
  HW-01..HW-17 与 A6–A10 待验证。
- 闭环 `MaxPulsesL/R` 默认 370 只是 JBG520 估算，必须实车标定。
- GUI 不负责烧录固件；烧录请用 `tinygo flash`。
