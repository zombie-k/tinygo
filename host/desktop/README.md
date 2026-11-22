# host/desktop — TinyGo STM32 双车 Tkinter 上位机

基于新协议 v1 的完整上位机，替代旧 `host/gui` 的分散脚本。依赖：
`tkinter`（Python 系统包）、`pyserial`、`matplotlib`。

## 安装依赖

```bash
python3 -m pip install -r host/desktop/requirements.txt
# Debian/Ubuntu 若缺少 tkinter：
sudo apt install python3-tk
```

> 注意：PyPI 上还有一个无关的 `serial` 序列化库。若 `import serial` 成功但
> `serial.tools` 不存在，请卸载它并安装 `pyserial`。

## 运行

```bash
# 默认自动列出串口
python3 host/desktop/main.py

# 指定串口/波特率
python3 host/desktop/main.py --port /dev/rfcomm0 --baud 115200

# 列出串口
python3 host/desktop/main.py --list-ports

# 协议自检（无需显示器/硬件）
python3 host/desktop/main.py --self-test
```

Linux 蓝牙串口通常为 `/dev/rfcomm0`；先配对/绑定：

```bash
sudo rfcomm bind 0 <HC-05 MAC> 1
```

Windows 串口为 `COMx`，在界面中刷新选择即可。

## 界面

- **连接**：串口选择/刷新、115200、连接状态、TX/RX/ERR 统计。
- **状态**：模式、Ready、PS2、Link、距离、实际轮速、偏航。
- **驾驶**：
  - 油门/转向（-100..100）、左右轮独立测试、Level；
  - “启用 UART 驾驶”显式进入 Link，并每 150ms 续期；
  - 普通驾驶用 `SetDrive`，轮速模式用 `SetWheel`（闭环标定）；
  - 模式按钮 Manual/Tracker/Auto(akeman)/Link，Ready ON/OFF，停止；
  - 键盘 W/S/A/D，空格急停。
- **调参**：
  - 循迹 PID（`SetPID`，默认 300/0/800）；
  - 速度环 PID（`SetSpeedPID`，默认 500/800/0）；
  - 编码器闭环开关、左右最大脉冲（`SetMaxPulses`）；
  - 遥测周期、Ping、读取状态、软复位、ResetYaw。
- **舵机/传感器**：转向角度/脉宽/回中、超声波云台角度、读距离/循迹/偏航。
- **监视/日志**：TX/RX 帧、结果码、遥测；保存日志；CSV 记录。
- **曲线**：速度 L/R、距离、偏航滚动曲线；暂停/清空。

## 安全与协议约定

- UART 驾驶必须显式进入 **Link**（`SetMode(3)` + `SetReady(1)`），之后每 150ms
  发送 `SetDrive`/`SetWheel`；固件 Link 超时为 500ms。
- 收到 `ResultNotReady`、遥测模式离开 Link、断线或急停时，上位机自动退出
  UART 驾驶并发送 `Chassis.Stop`，不会覆盖 PS2 接管。
- 红色急停随时可用；未连接时只清空界面并提示。
- 调参/舵机/传感器命令立即生效，但**只影响当前开机周期**；掉电恢复固件
  `config.go` 默认值。需要固化请改配置并重新编译。
- 闭环默认开启且参数未标定；首次闭环测试请架起车轮，先 `closedloop 0`
  标定方向和 `maxpulses`，再开启闭环（见 `docs/known-limitations.md`）。

## 文件

| 文件 | 作用 |
|---|---|
| `protocol.py` | 新协议 v1 编解码、CRC-8、流式解析、遥测 |
| `client.py` | pyserial 连接、读线程、事件队列、发送/序号/统计 |
| `app.py` | Tkinter 界面与业务逻辑 |
| `main.py` | 入口、`--self-test`、`--list-ports` |

旧版 `host/gui` 的三个脚本仍保留为参考，并通过 `../desktop/protocol.py` 共用
同一份协议实现；新功能请使用本目录。

## 已知限制

- 与固件一致：无硬件看门狗；arcade 无红外/Auto；MPU 无在线检测；实车
  HW-01..HW-17 待验证。
- 闭环 `MaxPulsesL/R` 默认 370 只是 JBG520 估算，必须实车标定。
- GUI 不负责烧录固件；烧录请用 `tinygo flash`。
