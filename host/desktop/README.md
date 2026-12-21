# host/desktop — TinyGo 原生 Qt 桌面上位机

本目录是仓库收口后的**唯一图形地面站**（基于 PyQt5 / PySide6 原生控件与 `QPainter`，零 Tkinter/Matplotlib/Web 重复实现；旧版 UI 已归档至 `legacy/host/desktop_old_ui/`）。

## 核心模块一览（零重叠）

| 文件 | 职责 |
| :--- | :--- |
| `protocol_gen.py` | 由 `scripts/gen-protocol.py --generate` 从 `pkg/protocol/schema.json` 自动生成的协议常量 |
| `protocol.py` | STM32 v1 串口帧编解码、CRC-8、24B/16B 遥测解析（导入 `protocol_gen`，经 `--check` 校验） |
| `relay.py` | 与 Go `pkg/relay` 对齐的中继模式 UDP 14B 分片重组与 `MEDIA_FRAME` 编解码（常量与 `AgentCmd/Rsp` 字段均纳入 `--check` 校验） |
| `client.py` | 统一客户端 `CarClient`（`SerialClient` 别名）：拆分 `_lock`/`_tx_lock`、`_conn_gen` 防止异步断连后句柄复活，透明支持 `serial://` 与 `udp://` |
| `demo_sim.py` | 离线 `--demo` 差速物理与超声/循迹仿真模型（从 `ground_station.py` 剥离） |
| `autotune.py` | 速度环 FOPDT 辨识 + IMC + 闭环坐标下降自动 PID 整定（支持 `--simulate`；UDP 模式自动发 `OP_SET_OWNER: pc` 抢占控制权） |
| `ground_station.py` | 地面站核心引擎（无 GUI 依赖）：`_tx_lock` 串行化驾驶/150ms 保活/急停杜绝 TOCTOU、24B 遥测 `pitch_deg` 同步、60s 遥测历史与树莓派中枢控制 |
| `ui/{qt_compat,styles,widgets,tabs}.py` | Qt 兼容层、QSS 样式与权限/视觉状态推导（零 Qt 依赖）、4 个 `QPainter` 自绘画布、左侧主视口与右侧四 Tab 布局混入 |
| `dashboard_qt.py` | **原生 Qt 主窗口编排**：后台异步命令队列 + 急停优先旁路（零 GUI 阻塞）、导出至当前工作目录 |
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

## 界面驾驶舱分区与协议映射

| 区域 / 标签页 | 内容 | 对应协议 / 通道 |
| :--- | :--- | :--- |
| **顶栏 + 状态胶囊 + 权限条** | 可编辑端点框（串口或 `udp://<IP>:9000`，UDP 自动置灰波特率）、Demo、`Offboard + Arm`、`ARM`、`DISARM`、急停（`Space`）；7 精简胶囊（含 `Owner` 与 `转向 AK/AR`）+ 单点权限横幅与「一键切回 PC 接管」 | `SetMode(3)` → `SetReady(1)` → 150ms 保活；急停 = `Chassis.Stop`；`OP_SET_OWNER: pc` |
| **左栏（自适应主视口 + 3×2 遥测卡）** | 支持 `FPV 图传` / `底盘态势` / `上下分屏` 与 `◀ 收起`；纯串口/Demo 自动显示 2D 底盘态势并隐藏三态条；UDP 有视觉时自动切至 FPV（叠加 5 点人脸 / COCO-17 骨架）并停靠 `STREAM / DETECT / TRACK` 三态条 | `EVT System.Telemetry` (10Hz)、`relay` `MEDIA_FRAME`、`AGENT_CMD/RSP` |
| **Tab 1：驾驶与云台** | 四模式切换 + 固件能力微徽章、AK/AR 转向策略切换、弹簧回中虚拟摇杆 + 全 Tab 生效的 WASD/方向键（`Esc` 退输入框焦点）、Wheel 双轮直控、Level、PCA9685 `ch0~ch3`（二维云台 Yaw/Pitch、Akeman 转向、声呐扫描与预设）、闭环/遥测、IMU 清零（外层 `QScrollArea` 兜底，`OwnerVision` 自动锁定底盘与云台） | `0x01 SetDrive`、`0x02 SetWheel`、`0x04 SetLevel`、`0x09 SetSteer`、`Steering 0x01/0x02/0x03/0x04`、`Sonar 0x02` |
| **Tab 2：实时示波器** | 轮速 L/R、超声（350mm 参考线）、IMU 偏航波形；暂停与导出 CSV（可配合左栏收起全宽查看） | 10Hz 遥测 60s 缓冲 |
| **Tab 3：调参与标定** | 子页切换：「固件 PID 与 Auto-Tune」（航向 PI/循迹 PID/速度 PID、`MaxPulses`、一键 Auto-Tune、导出 `config.go`）与「视觉追踪 PD (UDP)」（`track-mode`、`Yaw/Pitch Kp/Kd`、复位跟踪器） | `PERM_TUNE`（未武装或 Offboard）、`OP_SET_VISION` / `OP_RESET_TRACKER` |
| **Tab 4：协议日志** | 单调 `log_seq` 驱动 + 标签过滤（TX/RX/ERR/WARN/TUNE/SYS/RAW） | 全链路事件流 |

## 命令行自动 PID 调参（`autotune.py`）

```bash
python3 host/desktop/autotune.py --simulate
python3 host/desktop/autotune.py --port /dev/ttyUSB0 --baud 115200
```

完整三层架构（含模式 C 树莓派独跑与 `pkg/relay` 中继协议规范）见 [`docs/host-architecture.md`](../../docs/host-architecture.md)。
