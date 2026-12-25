# `host/` — PC 端驾驶舱、离线语音、蓝牙运维与 CLI 工具

## 1. 职责边界

- **负责**：所有运行在 PC / 控制台侧的人机交互与运维工具，包括统一原生 Qt 驾驶舱（含离线仿真、速度环 Auto-Tune 与离线中文语音控车）、HC-05/HC-06 蓝牙 SPP 配置与 `rfcomm` 工具，以及轻量无依赖的 Go 命令行调试工具 `ioctl`。
- **不负责**：车端实时控制闭环与 ONNX 推理（归 [firmware/](../firmware/README.md)、[edge/](../edge/README.md) 与 [vision/](../vision/README.md)）。

## 2. 目录与子系统图谱

| 子目录 | 语言 | 职责说明 | 模块文档 |
| :--- | :---: | :--- | :--- |
| `host/desktop/` | Python | 统一原生 Qt 驾驶舱（`CarSession`、高保真 `SimCar`、共享连接 `AutoTune`、`ui/` 与离线 `voice/`） | [desktop/README.md](desktop/README.md) |
| `host/desktop/ui/` | Python | 零 Qt 依赖的 `gating`/`theme` + 脏刷新 QPainter 控件、显式注入面板与独立 `voice_bar` 插件 | [desktop/ui/README.md](desktop/ui/README.md) |
| `host/desktop/voice/` | Python | 离线中文语音控车管线（AudioGate → SenseVoice → NLU → Ollama → Validator → STM32 机动原语） | [desktop/voice/README.md](desktop/voice/README.md) |
| `host/bluetooth/` | Python | HC-05/HC-06 AT 模式扫描/配置、Linux `rfcomm` 绑定与 Protocol v2 链路压测 | [bluetooth/README.md](bluetooth/README.md) |
| `host/ioctl/` | Go | 轻量 Protocol v2 命令行客户端（原生支持 `serial://` 与 `udp://`，复用生成 `String()` 枚举） | [ioctl/README.md](ioctl/README.md) |

## 3. 多通道接入矩阵

| 接入路径 | 支持工具 | 底层协议 | 适用场景 |
| :--- | :--- | :--- | :--- |
| USB / 串口直连 (`/dev/ttyUSB0`) | `desktop` / `ioctl` / `voice_cli` | Protocol v2 | 桌面标定、速度环 Auto-Tune、底层排障 |
| 蓝牙 SPP (`/dev/rfcomm0`) | `desktop` / `ioctl` / `btctl` | Protocol v2 | 无树莓派时的无线遥控与遥测 |
| 树莓派 Wi-Fi (`udp://ip:9000`) | `desktop` / `ioctl` / `voice_cli` | Relay v2 + Protocol v2 | FPV 实时图传、视觉模式切换、无线控车 |
| 离线高保真仿真 (`--demo`) | `desktop` / `voice_cli` | 本地 `SimCar` (100 Hz) | 无实车时的 GUI/语音/Auto-Tune 全功能联调 |

## 4. 上位机交互流

```mermaid
flowchart LR
  User["操作员 (键盘 / 摇杆 / 语音 / CLI)"] --> UI["desktop/ui 或 ioctl / voice_cli"]
  UI --> Sess["CarSession (串口 / UDP Relay v2 / SimCar)"]
  Sess <-->|"Protocol v2 / Relay v2"| Car["edge/agent 或 STM32 固件"]
```

## 5. 对外接口与关键不变量

- 全上位机共享 `pkg/protocol/schema.json` 生成的 Go/Python 常量（`protocol_gen.py` 与 `pkg/protocol/generated_gen.go`），零漂移手写协议字典。
- 所有可选能力（Qt、pyserial、SenseVoice ASR、Ollama LLM、离线 TTS）均保持清晰软依赖边界，缺失时优雅降级。

## 6. 构建、测试与关联文档

```bash
go test -count=1 ./host/ioctl && go build -o /dev/null ./host/ioctl
python3 host/desktop/main.py --self-test
python3 host/bluetooth/btctl.py --self-test
QT_QPA_PLATFORM=offscreen python3 -m unittest discover -s host/desktop -p 'test_*.py'
python3 -m unittest discover -s host/bluetooth -p 'test_*.py'
```

- 协议与中继规范：[docs/protocol.md](../docs/protocol.md)
- 离线语音管线详解：[docs/voice-pipeline.md](../docs/voice-pipeline.md)
