# `host/bluetooth/` — HC-05 / HC-06 蓝牙 SPP 运维与链路诊断工具

## 1. 职责边界

- **负责**：提供独立的 HC-05 / HC-06 蓝牙串口模块运维 CLI（`btctl.py`），涵盖本机串口枚举、蓝牙环境体检（`doctor`）、AT 波特率/行结束符只读探测、交互 AT 终端、波特率/名称/密码写入、`rfcomm` 绑定与 Protocol v2 `System.Ping` 端到端链路测试。
- **不负责**：驾驶舱 GUI 或多通道 UDP 图传（归 [host/desktop](../desktop/README.md)）。

## 2. 目录与文件图谱

| 文件 | 职责说明 |
| :--- | :--- |
| `btctl.py` | 全功能蓝牙运维 CLI（复用 `host/desktop/protocol.py` 的 Protocol v2 编码/解析器，默认 dry-run 保护写操作） |
| `test_btctl.py` | 无硬件单元测试：Protocol v2 金帧、MAC 规范化、`rfcomm` 命令计划与 `--self-test` 校验（5 个用例） |

## 3. 核心安全默认值与参数约定

| 操作类型 | 默认行为 | 生效方式 |
| :--- | :--- | :--- |
| `configure`（改写模块 ROLE/UART/NAME/PSWD） | 仅打印 dry-run 计划 | 显式传入 `--apply` 才写硬件 |
| `bind` / `unbind`（Linux `rfcomm` 设备绑定） | 仅打印 dry-run 计划 | 显式传入 `--apply` 才执行 |
| `link-test`（SPP 通信验证） | 发送 Protocol v2 `System.Ping`（`115200 8N1`） | 只读安全探活，不触发运动 |

## 4. 蓝牙建链与验证流

```mermaid
flowchart LR
  Doc["btctl.py doctor"] --> Scan["at-scan (只读探测 AT 波特率)"]
  Scan --> Cfg["configure --baud 115200 --apply"]
  Cfg --> Bind["bind <MAC> --apply -> /dev/rfcomm0"]
  Bind --> Link["link-test /dev/rfcomm0 (Protocol v2 System.Ping)"]
```

## 5. 对外接口与关键不变量

- 直接导入 `host/desktop/protocol.py` 与 `protocol_gen.py`，不复制 Protocol v2 帧构造或 CRC8 算法。
- `pyserial` 为软依赖：`ports`、`doctor`、`--self-test` 及 `unittest` 在无 `pyserial` 与无蓝牙硬件环境下均可正常运行。

## 6. 测试与使用示例

```bash
python3 host/bluetooth/btctl.py --self-test
python3 -m unittest discover -s host/bluetooth -p 'test_*.py'

# 体检与只读 AT 探测
python3 host/bluetooth/btctl.py doctor
python3 host/bluetooth/btctl.py ports
```

- Protocol v2 帧结构：[docs/protocol.md](../../docs/protocol.md)
- 上位机桌面连接：[host/desktop/README.md](../desktop/README.md)
