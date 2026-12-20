# host — 上位机工具目录

本目录包含 PC 端上位机工具，服务仓库内全部 4 套 STM32 固件（`akeman` / `arcade/enc` / `arcade/tt` / `follow`）。所有工具通过统一端点字符串透明支持直连串口（`serial://`）与经树莓派 [`edge/agent`](../edge/agent) 中继（`udp://<pi-ip>:9000`）。

| 子目录 | 语言 | 职责 | 详细文档 |
| :--- | :--- | :--- | :--- |
| [`desktop/`](desktop/README.md) | Python | 原生 Qt 地面站（驾驶 / 示波器 / PID / Auto-Tune / 视觉渲染与树莓派调参） | [`desktop/README.md`](desktop/README.md) |
| `ioctl/` | Go | 单条协议命令 CLI（基于 [`pkg/transport`](../pkg/transport)） | [`docs/host-architecture.md`](../docs/host-architecture.md) |
| `gamepad/` | Go | Switch/Xbox 手柄 20 Hz 驾驶工具（基于 [`pkg/transport`](../pkg/transport)） | [`docs/host-architecture.md`](../docs/host-architecture.md) |
| `bluetooth/` | Python | HC-05 扫描、AT 配置、`rfcomm` 绑定与链路测试（`btctl.py`） | [`bluetooth/Configuration.md`](bluetooth/Configuration.md) |

## 常用入口

```bash
python3 host/desktop/main.py --demo                           # Qt 地面站离线仿真
python3 host/desktop/main.py --port /dev/ttyUSB0              # 模式 A：PC 直连 STM32
python3 host/desktop/main.py --port udp://192.168.1.50:9000   # 模式 B：经树莓派 edge/agent
go run ./host/ioctl -port /dev/ttyUSB0 status                 # 单条命令查询
go run ./host/gamepad -port /dev/rfcomm0                      # 手柄 20Hz 驾驶
python3 host/bluetooth/btctl.py doctor                        # 蓝牙环境诊断
```

> 三种运行拓扑（模式 A/B/C）、`pkg/relay` UDP 分片协议、控制权仲裁与 STM32 权限速查详见 [`docs/host-architecture.md`](../docs/host-architecture.md) 与 [`docs/protocol.md`](../docs/protocol.md)。
