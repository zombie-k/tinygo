# host/desktop — TinyGo 原生 Qt 桌面上位机

本目录是仓库收口后的**唯一图形地面站**（基于 PyQt5 / PySide6 原生控件与 `QPainter`，零 Tkinter/Matplotlib/Web 重复实现；旧版 UI 已归档至 `legacy/host/desktop_old_ui/`）。

## 核心模块一览（零重叠）

| 文件 | 职责 |
| :--- | :--- |
| `protocol_gen.py` | 由 `scripts/gen-protocol.py --generate` 从 `pkg/protocol/schema.json` 自动生成的协议常量 |
| `protocol.py` | STM32 v1 串口帧编解码、CRC-8、24B/16B 遥测解析（导入 `protocol_gen`，经 `--check` 校验） |
| `relay.py` | 与 Go `pkg/relay` 对齐的中继模式 UDP 14B 分片重组与 `MEDIA_FRAME` 编解码（常量与 `AgentCmd/Rsp` 字段均纳入 `--check` 校验） |
| `client.py` | 统一客户端 `CarClient`（`SerialClient` 别名）：拆分 `_lock`/`_tx_lock`、`_conn_gen` 防止异步断连后句柄复活，透明支持 `serial://` 与 `udp://` |
| `autotune.py` | 速度环 FOPDT 辨识 + IMC + 闭环坐标下降自动 PID 整定（支持 `--simulate`；UDP 模式自动发 `OP_SET_OWNER: pc` 抢占控制权） |
| `ground_station.py` | 地面站核心引擎（无 GUI 依赖）：`_tx_lock` 串行化驾驶/150ms 保活/急停杜绝 TOCTOU、24B 遥测 `pitch_deg` 同步、60s 遥测历史与树莓派中枢控制 |
| `ui/{qt_compat,styles,widgets,tabs}.py` | Qt 兼容层、QSS 样式与唯一权威控制矩阵 `ui_control_matrix`（零 Qt 依赖）、4 个 `QPainter` 自绘画布、左侧主视口与右侧四 Tab 布局混入 |
| `voice/` | 本地语音/文本大模型控车引擎（零 GUI 依赖）：`schema`/`fastpath`(0ms 急停/撤防)/`planner`(Ollama)/`executor`/`demo_client`/`asr`(软依赖 CPU SenseVoice + PTT 录音) |
| `voice_cli.py` | 无头文本/麦克风语音控车 CLI（支持 `--demo`、`--mic`、`--dry-run`、`--max-throttle`、`--auto-arm`） |
| `dashboard_qt.py` | **原生 Qt 主窗口编排**：后台异步命令队列 + 急停优先旁路（零 GUI 阻塞）、导出至当前工作目录、语音指令条与「按住说话」PTT |
| `main.py` / `run.sh` | **统一薄启动入口**：无 Qt 环境可运行 `--self-test`/`--list-ports`，启动窗口时直接调用 `dashboard_qt.py` |

## 启动方式

```bash
# 安装依赖（二选一；仅用 udp:// 模式时甚至不需要 pyserial）
pip install PySide6 pyserial
# 或 Ubuntu 系统包:
sudo apt install -y python3-pyqt5 python3-serial

# 1) 模式 A：PC 直连 STM32（USB 串口或蓝牙）
python3 host/desktop/main.py --port /dev/ttyUSB0 --baud 115200
python3 host/desktop/main.py --port /dev/rfcomm0 --baud 115200

# 2) 模式 B：连接树莓派 car-agent（同时遥控、看遥测、看实时叠加视频与在线调 Kp/Kd）
python3 host/desktop/main.py --port udp://192.168.1.50:9000

# 3) 无 GUI 自检与单测
python3 host/desktop/main.py --self-test
python3 -m unittest discover -s host/desktop -p 'test_*.py'
```

## 界面驾驶舱分区与协议映射

| 区域 / 标签页 | 内容 | 对应协议 / 通道 |
| :--- | :--- | :--- |
| **顶栏 + 状态胶囊 + 权限条** | 可编辑端点框（串口或 `udp://<IP>:9000`，UDP 自动置灰波特率）、`Offboard + Arm`、`DISARM`、急停（`Space`）；7 精简胶囊（含 `Owner` 与 `转向 AK/AR`）+ 单点权限与指令拒收告警横幅、以及「一键切回 PC 接管」 | `SetMode(3)` → `SetReady(1)` → 150ms 保活；`SetReady(0)` 安全撤防；急停 = `Chassis.Stop`；`OP_SET_OWNER: pc` |
| **左栏（自适应主视口 + 3×2 遥测卡）** | 支持 `FPV 图传` / `底盘态势` / `上下分屏` 与 `◀ 收起`；纯串口自动显示 2D 底盘态势并隐藏三态条；UDP 有视觉时自动切至 FPV（叠加 5 点人脸 / COCO-17 骨架）并停靠 `STREAM / DETECT / TRACK` 三态条 | `EVT System.Telemetry` (10Hz)、`relay` `MEDIA_FRAME`、`AGENT_CMD/RSP` |
| **Tab 1：驾驶与云台** | 四模式切换 + 固件能力微徽章、AK/AR 转向策略切换、弹簧回中虚拟摇杆 + 全 Tab 生效的 WASD/方向键（`Esc` 退输入框焦点）、Wheel 双轮直控、Level、PCA9685 `ch0~ch3`（二维云台 Yaw/Pitch、Akeman 转向、声呐扫描与预设）、闭环/遥测、IMU 清零（外层 `QScrollArea` 兜底，`OwnerVision` 自动锁定底盘与云台） | `0x01 SetDrive`、`0x02 SetWheel`、`0x04 SetLevel`、`0x09 SetSteer`、`Steering 0x01/0x02/0x03/0x04`、`Sonar 0x02` |
| **Tab 2：实时示波器** | 轮速 L/R、超声（350mm 参考线）、IMU 偏航波形；暂停与导出 CSV（可配合左栏收起全宽查看） | 10Hz 遥测 60s 缓冲 |
| **Tab 3：调参与标定** | 子页切换：「固件 PID 与 Auto-Tune」（航向 PI/循迹 PID/速度 PID、`MaxPulses`、一键 Auto-Tune、导出 `config.go`）与「视觉追踪 PD (UDP)」（`track-mode`、`Yaw/Pitch Kp/Kd`、复位跟踪器） | 全态调参（`OwnerVision` 下锁定）、`OP_SET_VISION` / `OP_RESET_TRACKER` |
| **Tab 4：协议日志** | 单调 `log_seq` 驱动 + 标签过滤（TX/RX/ERR/WARN/TUNE/SYS/RAW） | 全链路事件流 |

## 本地语音控车配置与 Phase 4 实车三步联调清单

语音识别与录音为**全软依赖**：未安装语音库时，纯文本指令条、`--demo`、Qt 驾驶舱与全量离线单测不受任何影响。本地 ASR 强制 `provider="cpu"`，不抢占 Ollama 4GB GPU 显存。

### 1. 安装依赖与下载 SenseVoice-Small (int8) 模型

```bash
# 1) 安装可选本地 CPU 语音识别与录音依赖（缺 sounddevice 时自动回退系统 /usr/bin/arecord）
pip install -r host/desktop/requirements-voice.txt

# 2) 一键下载并校验官方 SenseVoice-Small (int8) 模型至 ~/.cache/tinygo-car/sense-voice
#    也可通过环境变量 CAR_ASR_MODEL_DIR 或命令行 --asr-model-dir 指定自定义目录
./scripts/download-asr-model.sh

# 3) 上车前零硬件试麦预演（仅跑 ASR -> 0ms Fast-Path / Ollama -> 安全校验，不下发任何串口/UDP 帧）
python3 host/desktop/voice_cli.py --demo --dry-run --mic --max-throttle 30
python3 host/desktop/main.py --demo --dry-run --max-throttle 30
```

### 2. Phase 4 实车三步联调清单（安全由低到高）

1. **架空验极性（车轮离地 + `serial://`）**
   - 先带 `--dry-run` 试麦确认识别与限幅计划无误；再去掉 `--dry-run` 实控：
     ```bash
     python3 host/desktop/main.py --port /dev/ttyUSB0 --baud 115200 --max-throttle 30
     # 或无头终端 PTT：
     python3 host/desktop/voice_cli.py --port /dev/ttyUSB0 --baud 115200 --mic --max-throttle 30
     ```
   - 手动点击 `Offboard + Arm`（或 CLI 输入 `:arm`，默认关闭 `--auto-arm` 防误动），依次核对：前进/后退、左转/右转、云台抬头(`Pitch-`)/低头(`Pitch+`)/左(`Yaw-`)/右(`Yaw+`)、声呐左(`180°`)/正前(`90°`)/右(`0°`)，以及喊“停/急停”与按 `Space` 立即中断录音并锁存急停。
2. **落地低速限幅（`--max-throttle 30`）**
   - `--max-throttle 30` 按比例将默认油门上限由前进 45 / 倒车 30 收紧为 **前进 30 / 倒车 20**。
   - 在平坦室内地面测试慢速前进 1~2s，验证前方 `< 350mm` 超声遇障停（且允许倒车脱困）、500ms 断链看门狗保护及随时按 `Space` 打断。
3. **UDP 视觉三态与 `OwnerVision` 仲裁（`udp://<Pi-IP>:9000`）**
   - 连接树莓派中枢：`python3 host/desktop/main.py --port udp://<Pi-IP>:9000 --max-throttle 30`。
   - 依次测试“开启视觉追踪”（切 `TRACK` / `OwnerVision`）→ 视觉接管期间说“往前走/云台抬头”（必须被安全拒绝并提示先说“别跟了”）→ 说“别跟了”（0ms Fast-Path 撤防退权回 `OwnerPC` 且不锁存 Failsafe）→ 恢复 PC 控制。

## 命令行自动 PID 调参（`autotune.py`）

```bash
python3 host/desktop/autotune.py --simulate
python3 host/desktop/autotune.py --port /dev/ttyUSB0 --baud 115200
```

完整三层架构（含模式 C 树莓派独跑与 `pkg/relay` 中继协议规范）见 [`docs/host-architecture.md`](../../docs/host-architecture.md)。
