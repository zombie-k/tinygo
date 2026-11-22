# TinyGo STM32F103C8T6 双车项目

两台基于 STM32F103C8T6（Blue Pill）的 TinyGo 小车：

| 目录 | 车型 | 说明 |
|---|---|---|
| `app/stm32/akeman` | 阿克曼 | 前轮转向舵机 + 后轮差速，MPU6050，自动避障，编码器闭环 |
| `app/stm32/arcade` | 差速 | 左右轮差速，PS2 手动 + 循迹，编码器闭环 |

两车均使用 `pkg/dwt` 10ms 节拍（带失效保护）；编码器闭环速度环默认开启，可在 `config.go` 或通过 `host/ioctrl closedloop` 关闭。未使用的历史工程代码统一归档在 `archive/`，不参与构建。

## 构建

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
```

## 烧录

```bash
tinygo flash -target=bluepill ./app/stm32/akeman
tinygo flash -target=bluepill ./app/stm32/arcade
```

## 测试

```bash
go test ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link   # 56 项
```

## 上位机

新上位机为 `host/desktop`（Tkinter，依赖 Python 系统 `tkinter`、`pyserial`、`matplotlib`）：

```bash
python3 -m pip install -r host/desktop/requirements.txt   # pyserial、matplotlib
sudo apt install python3-tk                               # Debian/Ubuntu 若缺 tkinter

python3 host/desktop/main.py                              # 启动 GUI，自动列出串口
python3 host/desktop/main.py --port /dev/rfcomm0 --baud 115200
python3 host/desktop/main.py --list-ports                 # 列出串口
python3 host/desktop/main.py --self-test                  # 协议自检（无需显示器/硬件）
```

界面覆盖连接（端口刷新、TX/RX/ERR）、驾驶（油门/转向、左右轮、模式、Ready、急停、WASD/空格）、调参（循迹/速度 PID、闭环、最大脉冲、遥测周期、Ping/Status/Reset）、舵机/传感器、监视日志与 CSV、速度和偏航曲线。UART 驾驶必须显式启用 Link + Ready，之后每 150ms 续期；`ResultNotReady`、遥测离开 Link、断线或急停会停止续期并发送 `Chassis.Stop`。设置保存在 `~/.tinygo_car_ui.json`。详见 `host/desktop/README.md`。

`host/gui` 下的 `ui.py`/`pid.py`/`simulator.py` 为旧版 GUI（legacy），仅作参考，并统一复用 `host/desktop/protocol.py`；新功能请使用 `host/desktop`。

## 资源与状态

- 最终尺寸（`-size short`）：akeman Flash 39,420 / RAM 7,032；arcade Flash 34,092 / RAM 7,024。
- 编码器闭环默认开启，但 `MaxPulsesL/R` 与 PID 未实车标定；首次烧录请架空车轮或先 `./ioctrl closedloop 0`。
- 实车验证（HW-01..HW-17）与已知限制见 `docs/known-limitations.md`。

## 文档

- 需求：`docs/requirements.md`
- 实现说明：`docs/implementation.md`
- 协议：`docs/protocol.md`
- 硬件与接线：`docs/hardware.md`
- 验证清单：`docs/verification.md`
- **已知限制与待实车验证**：`docs/known-limitations.md`
- 重构分析：`docs/analysis.md`
- 历史归档：`archive/README.md`
