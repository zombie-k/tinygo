# host/desktop — TinyGo 原生 Qt 桌面上位机

本目录是仓库收口后的**唯一图形地面站**（基于 PyQt5 / PySide6 原生控件与 `QPainter`，零 Tkinter/Matplotlib/Web 重复实现；旧版 UI 已归档至 `legacy/host/desktop_old_ui/`）。

## 文件职责一览（7 个核心文件，零重叠）

| 文件 | 职责 |
| :--- | :--- |
| `protocol.py` | STM32 v1 串口帧编解码、CRC-8、24B/16B 遥测解析（经 `scripts/gen-protocol.py --check` 校验） |
| `relay.py` | 与 Go `pkg/relay` 对齐的中继模式 UDP 14B 分片重组与 `MEDIA_FRAME` 编解码（纯标准库，零外部依赖） |
| `client.py` | 统一客户端 `CarClient`（含 `parse_endpoint`、兼容别名 `SerialClient`）：透明支持 `serial://`（`/dev/ttyUSB0`、`/dev/rfcomm0`）与 `udp://<树莓派IP>:9000` |
| `autotune.py` | 速度环 FOPDT 辨识 + IMC + 闭环坐标下降自动 PID 整定（支持 `--simulate` 离线验证） |
| `ground_station.py` | 地面站核心引擎（无 GUI 依赖）：连接管理、150ms Offboard 保活、急停状态机、60s 遥测历史、树莓派中枢控制与 `--demo` 离线仿真 |
| `dashboard_qt.py` | **原生 Qt 界面本体**（PySide6 / PyQt5 自动兼容）：2D 底盘态势图 + **视觉与树莓派实时渲染** + 示波器 + PID/Auto-Tune + 协议日志 |
| `main.py` / `run.sh` | **统一薄启动入口**：无 Qt 环境可运行 `--self-test`/`--list-ports`，启动窗口时直接调用 `dashboard_qt.py` |

## 启动方式

```bash
# 安装依赖（二选一；仅用 udp:// 模式时甚至不需要 pyserial）
pip install PySide6 pyserial
# 或 Ubuntu 系统包:
sudo apt install -y python3-pyqt5 python3-serial

# 1) 离线 Demo 仿真
python3 host/desktop/main.py --demo

# 2) 模式 A：PC 直连 STM32（USB 串口或蓝牙）
python3 host/desktop/main.py --port /dev/ttyUSB0 --baud 115200
python3 host/desktop/main.py --port /dev/rfcomm0 --baud 115200

# 3) 模式 B：连接树莓派 car-agent（同时遥控、看遥测、看实时叠加视频与在线调 Kp/Kd）
python3 host/desktop/main.py --port udp://192.168.1.50:9000

# 4) 无 GUI 自检与单测
python3 host/desktop/main.py --self-test
python3 -m unittest discover -s host/desktop -p 'test_*.py'
```

## 界面 5 大功能区与协议映射

| 区域 / 标签页 | 内容 | 对应协议 / 通道 |
| :--- | :--- | :--- |
| **顶栏** | 可编辑端点框（串口或 `udp://<IP>:9000`）、Demo、`Offboard + Arm`、`ARM`、`DISARM`、红色急停（`Space`） | `SetMode(3)` → `SetReady(1)` → 150ms 保活；急停 = `Chassis.Stop`（可瞬间抢占树莓派视觉控制权） |
| **状态横幅 + 左侧态势图** | 遥测延迟、8 位 flags 指示灯、2D 底盘态势图（350mm 声呐扇区、5 路循迹、轮速柱、偏航罗盘）+ 6 张数值卡 | `EVT System.Telemetry` (10Hz) |
| **Tab 1：驾驶与执行器** | 弹簧回中虚拟摇杆 + WASD/方向键按住驾驶、左右轮直控、Level、转向/声呐舵机、闭环/遥测开关、IMU 清零 | `0x01 SetDrive`、`0x02 SetWheel`、`0x04 SetLevel`、`Steering 0x01/0x02/0x03`、`Sonar 0x02` |
| **Tab 2：视觉与树莓派** | 原生 `QPainter` 渲染树莓派推送的 JPEG + 检测框/死区/误差线/HUD；一键切换控制权（`vision` ↔ `pc`）、复位跟踪器、在线调 `track-mode`/`Yaw/Pitch Kp/Kd`；二维云台直测 | `relay` `MEDIA_FRAME`、`AGENT_CMD/RSP`、`Steering 0x04 Gimbal` |
| **Tab 3：实时示波器** | 轮速 L/R、超声（350mm 参考线）、IMU 偏航波形；暂停与导出 CSV | 10Hz 遥测 60s 缓冲 |
| **Tab 4：PID 与标定** | 航向 PI(`0x08`)、循迹 PID(`0x03`)、速度 PID(`0x05`)、`MaxPulses`(`0x07`)、闭环(`0x06`)、一键 Auto-Tune、导出 `config.go` | `PERM_TUNE`（未武装或 Offboard） |
| **Tab 5：协议日志** | 单调 `log_seq` 驱动 + 标签过滤（TX/RX/ERR/WARN/TUNE/SYS/RAW） | 全链路事件流 |

## 命令行自动 PID 调参（`autotune.py`）

```bash
python3 host/desktop/autotune.py --simulate
python3 host/desktop/autotune.py --port /dev/ttyUSB0 --baud 115200
```

完整三层架构（含模式 C 树莓派独跑与 `pkg/relay` 中继协议规范）见 [`docs/host-architecture.md`](../../docs/host-architecture.md)。
