# host/desktop — TinyGo STM32 智能小车上位机（Python 原生仪表盘 + 可选 Web + 传统 Tkinter）

本目录是 canonical 上位机，所有模式均复用同一套已验证底层：
- `protocol.py`：v1 串口帧编解码、CRC-8、16B 遥测解析（经 `scripts/gen-protocol.py --check` 校验）
- `client.py`：`SerialClient` 独立串口读线程与事件队列
- `autotune.py`：FOPDT 辨识 + IMC + 闭环坐标下降自动 PID 整定
- `ground_station.py`：统一上位机核心引擎（连接管理、150ms Link 保活续期、急停状态机、60s 遥测缓存、后台自动调参与 Demo 离线仿真）

## 0. 首推：原生 Qt 桌面上位机（`dashboard_qt.py`，PySide6 / PyQt5 自动兼容，零卡顿）

原生 C++ 控件（`QSpinBox` 精确数字输入）+ `QPainter` 抗锯齿示波器（<2ms/帧），中文原生清晰，完全无 Tkinter/matplotlib 卡顿：

```bash
# 安装依赖（二选一）
pip install PySide6 pyserial
# 或 Ubuntu 系统包: sudo apt install python3-pyqt5 python3-serial

# 离线 Demo 或连真机
python3 host/desktop/dashboard_qt.py --demo
python3 host/desktop/dashboard_qt.py --port /dev/rfcomm0 --baud 115200
```

界面与固件协议 1:1 对应（`firmware/comm/commander.go`）：

| 区域 | 内容 | 协议 / 规则 |
| --- | --- | --- |
| 顶栏 | 串口/Demo、`Link + Arm`、`ARM`、`DISARM`、红色急停（`Space`） | `SetMode(3)`→`SetReady(1)`→150ms `SetDrive` 保活；急停 = `Chassis.Stop` |
| 状态横幅 | 遥测延迟、模式、ARMED/FAILSAFE/AVOID/OBSTACLE/LINK/PS2/IMU、闭环、UART 驾驶 | 遥测 flags 8 位全部可视化 |
| 权限横幅 | 实时说明当前能做什么 | `PERM_DRIVE`：Link 且已武装；`PERM_TUNE`：未武装或 Link（否则 `BUSY`） |
| 驾驶与执行器 | 弹簧回中虚拟摇杆（可 Hold）+ WASD/方向键按住驾驶；Wheel 左右轮直控台架标定；Level；舵机角度 / 脉宽 µs / 回中；声呐云台角度 + 预设 | `0x01 SetDrive`、`0x02 SetWheel`、`0x04 SetLevel`、`Steering 0x01/0x02/0x03`、`Sonar 0x02` |
| 实时示波器 | 轮速 L/R、超声（350mm 参考线）、偏航；暂停；导出 CSV | 10Hz 遥测 |
| PID 与标定 | 航向 PI、循迹 PID、速度 PID、`MaxPulses L/R`、闭环；一键 Auto-Tune；导出 config.go（含 Heading/Line/Speed） | `0x08`、`0x03`、`0x05`、`0x07`、`0x06` |
| 协议日志 | 单调 `log_seq` 驱动（环形缓冲满 200 条后仍实时刷新）+ 标签过滤 | TX/RX/ERR/WARN/TUNE/SYS/RAW |

安全细节：所有滑条/摇杆写入经 60ms 合并节流（同一参数只发最新值，避免 STM32 8 槽 Mailbox 溢出）；摇杆松手、急停、切换 Drive/Wheel 时的归零立即下发；键盘驾驶忽略 autoRepeat、松键归零、窗口失焦自动清零，焦点在数字/文本输入框时不劫持按键。

## 1. 轻量备用：matplotlib 版上位机（`dashboard_py.py`）

采用 `matplotlib + numpy` 深色仪表盘，**彻底规避 Conda/Ubuntu Tkinter 中文字体发糊问题**，包含 2D 底盘态势图（5 路循迹灯、350mm 声呐雷达扇区、转向角与轮速柱）、3 通道 60s 实时波形、一键 `Auto-Tune` 阶跃响应图、急停与一键导出 `config.go`：

```bash
# 离线 Demo 仿真体验（无需接 STM32）
python3 host/desktop/dashboard_py.py --demo

# 连接真实 STM32 / HC-05 蓝牙串口
python3 host/desktop/dashboard_py.py --port /dev/rfcomm0 --baud 115200
```

快捷键：`WASD` / 方向键控制油门与转向，`Space` 立即急停。

## 2. 可选：本地 Web 仪表盘（`web_server.py` + `web_ui.html`）

零额外 Python 依赖（纯标准库 `http.server` + SSE），共享同一套 `ground_station.py`：

```bash
python3 host/desktop/web_server.py --demo --port 8088
# 或连接真机
python3 host/desktop/web_server.py --serial /dev/rfcomm0 --baud 115200 --port 8088
# 浏览器打开 http://127.0.0.1:8088/
```

## 3. 命令行自动 PID 调参（`autotune.py`）

```bash
# 离线电机仿真验证
python3 host/desktop/autotune.py --simulate
# 实车自动辨识与整定
python3 host/desktop/autotune.py --port /dev/rfcomm0 --baud 115200
```

## 4. 传统 Tkinter 界面（保留兼容）

```bash
./host/desktop/run.sh
./host/desktop/run.sh --port /dev/rfcomm0 --baud 115200
./host/desktop/run.sh --self-test
```

蓝牙配对与 `/dev/rfcomm0` 绑定见 `host/bluetooth/btctl.py` 与 `host/bluetooth/Configuration.md`。
