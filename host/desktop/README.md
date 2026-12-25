# `host/desktop/` — 原生 Qt 驾驶舱、事件会话与速度环 Auto-Tune

## 1. 职责边界

- **负责**：PC 端统一上位机应用核心，包含 Protocol v2 与 Relay v2 Python 协议层、单级事件驱动 `CarSession`、高保真 100 Hz 离线仿真小车 `SimCar`、复用活跃连接的 FOPDT/IMC 速度环自动调参 `autotune.py`、配置片段/CSV 导出，以及 Qt 界面（`ui/`）与离线中文语音管线（`voice/`）的统一装配。
- **不负责**：固件实时控制执行（归 [firmware/](../../firmware/README.md)）与车端视觉推理（归 [edge/agent](../../edge/agent/README.md)）。

## 2. 目录与文件图谱

| 文件 / 子目录 | 职责说明 |
| :--- | :--- |
| `main.py` | 统一 CLI 入口（`--demo`、`--port`、`--voice`、`--list-ports`、`--self-test`） |
| `protocol_gen.py` | 由 `scripts/gen-protocol.py` 自动生成的 Protocol v2 / Relay v2 常量与名称映射表（禁手改） |
| `protocol.py` | Protocol v2 帧编解码、滑动窗口 `FrameParser`、24B `TelemetrySnapshot` 与 7B Status 解码 |
| `relay.py` | 零依赖 Relay v2 14B 分片/单调重组、带 `req_id` 控制信令与紧凑二进制媒体帧编解码 |
| `session.py` | 单级事件驱动 `CarSession`（2 把锁 `_io_lock`/`_state_lock`、单套 600 点历史 deque、`_stop_gen` 防复活、回显锁与脏位通知） |
| `sim_car.py` | 高保真 Protocol v2 离线仿真车（AkeMan 75° / Arcade 80°、右手系 CCW+、50ms ‰ 速度环与 SlewLimit、阿克曼几何比、`TurnAngle`/`DriveDist`） |
| `autotune.py` | FOPDT + IMC + 闭环寻优速度环 Auto-Tune（`SessionTarget` 复用活跃 `CarSession`，不中断连接、不黑屏、不禁用急停；采用固件 `UptimeMs16` 去无线抖动） |
| `exporter.py` | 统一生成 STM32 `config.go` 标定片段与 60s 遥测 CSV 导出 |
| `voice_cli.py` | 无头中文语音/文本控车独立 CLI（复用 `CarSession` + `SimCar` + `voice/`） |
| `ui/` | 零 Qt 依赖 `gating`/`theme` + 脏刷新原生 Qt 驾驶舱组件（[ui/README.md](ui/README.md)） |
| `voice/` | 离线中文语音控制管线（[voice/README.md](voice/README.md)） |
| `test_*.py` | 协议/中继、会话/Auto-Tune（含急停恒可用）、离屏 Qt 渲染与语音全管线单测（26 个用例，0 skip） |

## 3. 核心线程模型与锁序不变量

| 锁 / 线程 | 归属 | 严格不变量 |
| :--- | :--- | :--- |
| `_io_lock` | `CarSession` 传输连接/发包/断开 | 绝不在持有 `_state_lock` 时调用阻塞 I/O 或获取 `_io_lock` |
| `_state_lock` | `TelemetrySnapshot` / 600 点历史 / 脏位 / 日志 | 快速拷贝快照与消费脏位，零阻塞 |
| `_stop_gen` | 急停代际计数器 | 任何急停递增 `_stop_gen`，丢弃所有在途旧驾驶/保活帧防复活 |
| `SessionTarget` | `autotune.py` 后台调参线程 | 仅挂起常规摇杆保活并注册观察者，保持驾驶舱遥测在线与急停按钮恒可用 |

## 4. 会话与界面数据流

```mermaid
flowchart LR
  Link["Serial / UDP Relay v2 / SimCar"] --> Sess["CarSession (读线程 + 保活线程 -> TelemetrySnapshot + dirty_bits)"]
  Sess -->|"consume_dirty()"| UI["ui/MainWindow (按脏位增量刷新)"]
  Sess <-->|"复用活跃连接"| AT["autotune.py (UptimeMs16 FOPDT/IMC)"]
  Voice["voice/VoiceController"] --> Sess
```

## 5. 对外接口与关键不变量

- **急停最高优先级**：`connected or autotune_running` 时急停按钮恒可用；Space / STOP 同步中断语音、PTT 与 Auto-Tune 并直发 `System.Stop`。
- **软依赖清洁隔离**：`pyserial`、`PySide6`/`PyQt5`、`sounddevice`/`sherpa-onnx`/`Ollama` 均按需加载；协议自检、无头测试与仿真模式零重型依赖。

## 6. 运行、测试与关联文档

```bash
python3 host/desktop/main.py --self-test
QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s host/desktop -p 'test_*.py'

# 启动离线仿真驾驶舱（或实车串口 / UDP）
python3 host/desktop/main.py --demo --demo-car akeman
python3 host/desktop/main.py --port udp://192.168.1.50:9000
```

- UI 零 Qt 门控与控件细节：[host/desktop/ui/README.md](ui/README.md)
- 离线语音管线：[host/desktop/voice/README.md](voice/README.md)
- 全栈架构：[docs/architecture.md](../../docs/architecture.md)
