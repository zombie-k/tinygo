# TinyGo STM32F103C8T6 双车项目

两台基于 STM32F103C8T6（Blue Pill）的 TinyGo 小车：

| 目录 | 车型 | 说明 |
|---|---|---|
| `app/stm32/akeman` | 阿克曼 | 前轮转向舵机 + 后轮差速，MPU6050，自动避障，编码器闭环 |
| `app/stm32/arcade` | 差速 | 左右轮差速，PS2 手动 + 循迹，编码器闭环 |

两车均使用 `pkg/dwt` 10ms 节拍（带失效保护）；编码器闭环速度环默认开启，可在 `config.go` 或通过 `host/ioctrl closedloop` 关闭。硬件驱动统一在仓库根目录 `drivers/`（不经 `pkg/drivers`）；旧 `sensor/*`、`pkg/remote`、`pkg/display` 驱动已归档到 `archive/`，活跃代码不再引用，归档代码不参与构建。

## 驱动层

| 包 | 接口/实现 | 说明 |
|---|---|---|
| `drivers/motor` | `Driver`（`SetSpeed`/`Stop`/`Brake`）、纯 `Normalize`/`Duty`、`TB6612FNG` | TB6612 总使能 STBY 高有效；默认 STBY 硬件拉高（`HasSTBY=false`），接 GPIO 时置 true；PWM 默认 20kHz（`MotorPeriodNs=50_000`）；`Stop`=滑行、`Brake`=短路刹车 |
| `drivers/tracking` | `Sensor`/`Reading`、纯 `Compute`、`Digital` | 5 路低有效，权重 +200/+100/0/-100/-200，输出误差与掩码 |
| `drivers/sonar` | `Sensor`/`Reading`、纯 `PulseNanosToMM`/`Median3`/`ValidMM`、`HCSR04` | Echo 双边沿 DWT 中断计时；`Valid` 表示有新有效回波（>0..4000mm） |
| `drivers/imu` | `Sensor`/`Sample`、纯 `YawIntegrator`、`MPU6050` | 死区/`dt` 截断/符号可配；内部用 int64 `UnixNano`，避免 `time.Time` 字段引入反射/tzdata 依赖链 |
| `drivers/gamepad` | `Gamepad`/`Buttons`/`Axis`、纯 `Decode`/`StickPercent`/`Down`/`Pressed`、`PS2` | 软件 SPI；摇杆 ±90，死区 118..138 |
| `drivers/oled` | `Screen`（`Clear`/`ShowLine`/`Flush`/`Display`/`Wait`/`Size` 等）、`SSD1306` | 1024 字节显存双缓冲；`Flush` 经 DMA1_Channel6/I2C1_TX 非阻塞发送，忙时丢帧；DMA 不可用回退阻塞 I2C；`Display` 是 `Flush` 的兼容别名 |

纯逻辑部分（`Normalize`/`Duty`、`Compute`、`PulseNanosToMM` 等）不导入 `machine`，可在主机侧测试；硬件实现文件带 `//go:build tinygo`，因此 `go test ./drivers/...` 不会编译 TinyGo 专属代码。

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
go test ./drivers/... ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link   # 73 项（drivers 17 + 原有 56）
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

- 最终尺寸（`-size short`，驱动层重写后实测）：akeman Flash 43,580 / RAM 7,000；arcade Flash 37,212 / RAM 6,992。
- 编码器闭环默认开启，但 `MaxPulsesL/R` 与 PID 未实车标定；首次烧录请架空车轮或先 `./ioctrl closedloop 0`。
- TB6612 的 STBY 默认按“硬件已拉高”处理；若模块 STBY 接 GPIO，需在 `config.go` 填 `STBY` 并置 `HasSTBY=true`，否则电机不转。
- OLED DMA 刷新尚未在实车验证；若出现花屏可调用 `SetDMA(false)` 回退阻塞 I2C。
- 旧驱动归档：`archive/sensor/motor/l298n.go`、`archive/sensor/tracking/track.go`、`archive/sensor/ultrasonic/hcsr04.go`、`archive/sensor/mpu6050/*`、`archive/pkg/remote/playstation.go`、`archive/pkg/display/oled.go`。
- 实车验证（HW-01..HW-21）与已知限制见 `docs/known-limitations.md`。

## 文档

- 需求：`docs/requirements.md`
- 实现说明：`docs/implementation.md`
- 协议：`docs/protocol.md`
- 硬件与接线：`docs/hardware.md`
- 验证清单：`docs/verification.md`
- **已知限制与待实车验证**：`docs/known-limitations.md`
- 重构分析：`docs/analysis.md`
- 历史归档：`archive/README.md`
