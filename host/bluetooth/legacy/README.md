# legacy 蓝牙脚本

这些脚本已被 `../btctl.py` 取代，仅保留用于对照旧调试习惯：

| 文件 | 旧用途 / 问题 |
|------|----------------|
| `aaa.py` | 全波特率/行结束符暴力扫描；硬编码 `/dev/ttyUSB0`，任意回显都当成功 |
| `check_bt.py` | 只测 `AT` 的连通性诊断；端口变量重复定义 |
| `config_bt.py` | 直接写模块配置，无 dry-run、无参数校验、无统一恢复流程 |
| `read_bt.py` | `/dev/rfcomm0` 原始十六进制抓包 |
| `term_bt.py` | AT 交互终端；端口/波特率硬编码 |
| `rfcomm0.sh` | 硬编码 MAC 的 rfcomm bind 脚本 |

新入口：

```bash
python3 host/bluetooth/btctl.py --help
python3 host/bluetooth/btctl.py doctor
python3 host/bluetooth/btctl.py at-scan --port /dev/ttyUSB0
python3 host/bluetooth/btctl.py configure --port /dev/ttyUSB0 --apply
python3 host/bluetooth/btctl.py bind --mac AA:BB:CC:DD:EE:FF --apply
python3 host/bluetooth/btctl.py link-test --port /dev/rfcomm0
```

不要再从新文档或脚本中引用本目录。
