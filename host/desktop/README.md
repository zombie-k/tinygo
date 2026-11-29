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
