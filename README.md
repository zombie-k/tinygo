# TinyGo STM32F103 双车固件（AkeMan / Arcade）

PCB V2 + STM32F103C8T6（Blue Pill）的两辆小车固件与上位机工具，使用
TinyGo（`-target=bluepill`）构建。仓库同时保留分层重写前的实验代码与历史
文档，但**生产入口只有 `firmware/akeman` 与 `firmware/arcade`**。

> **⚠️ 尚未实车验证**
> 当前代码仅通过电脑侧编译、单元测试与静态检查。所有实车项（方向、PID、
> 舵机 trim、`YawSign`、`LineOrder`、阈值、`MaxPulses`、TB6612 20kHz/STBY、
> OLED DMA、电源/堵转/长稳）均未执行，见
> [`docs/verification.md`](docs/verification.md) 与
> [`docs/known-limitations.md`](docs/known-limitations.md)。在回填实车结果
> 之前，不得声称已调参或已验证。

## 两车差异

| 项目 | AkeMan | Arcade |
|------|--------|--------|
| 底盘/混控 | Ackermann（内侧减速）+ 前轮转向舵机 ch0 | Arcade 差速混控，无转向舵机 |
| 模式 | Manual / Tracker / Auto 避障 / Link | Manual / Tracker / Link（`AllowAuto=false`） |
| 传感器 | 5 路循迹、HC-SR04（扫描）、前向双 IR、MPU6050 | 5 路循迹、HC-SR04 |
| PS2 | 是（`firmware/internal/drivers/ps2`） | 是 |
| 电机 | TB6612FNG，20kHz，STBY 硬件上拉（可选 GPIO） | 同左 |
| 速度环 | 编码器闭环，50ms，默认开启 | 同左 |
| 显示 | SSD1306 整帧 DMA + 阻塞回退 | 同左 |
| 默认模式 | Manual | Tracker |
| Tracking5 | **PC1** | **PC14** |
| 主循环 | `time.Sleep` 固定 10ms 网格 | 同左（`time.Sleep` 固定 10ms 网格） |

两车共享 `firmware/internal/control`（模式/安全/混控/PID/循迹/避障/Link/
编码器速度环）、`firmware/internal/comm`（协议命令 → 状态/应答/动作）与
`pkg/protocol`，但**不合并**各自的底盘算法与 `Update` 策略。

## 架构

```
host/* ───────────────► pkg/protocol, pkg/textfmt
firmware/{akeman,arcade} ─► firmware/internal/*
  ├─ board      (machine)   引脚真相（含 TB6612 STBY）、DisableJTAG
  ├─ control    (纯)        模式/安全门/混控/PID/循迹/避障/Link/速度环
  ├─ comm       (纯)        协议 → State/Reply/Action、权限表
  └─ drivers    (machine)   motor(TB6612)/tracking/ultrasonic/mpu6050/
                            encoder/ps2/oled(DMA)/servo/dwt
pkg/protocol               帧格式/编解码/遥测/mailbox（Go + Python 共用）
pkg/textfmt                无 strconv 的整数格式化（Itoa/AppendItoa/HexString）
docs/                      canonical 文档 + 过程/归档文档
legacy/                    重写前旧 pkg/*、sensor/* 与实验代码（不参与构建）
```

- 依赖单向：`control`/`comm`/`pkg/protocol`/`pkg/textfmt` 为纯包，不导入
  `machine`、`time` 或驱动；时间以 `nowMs int64` 注入，可在 host `go test`。
- 单硬件所有者：初始化后只有 10ms 主循环写 I2C/UART；唯一 UART RX
  goroutine 只做 `Decoder.Feed` + `mailbox.Push`。
- 电机为 **TB6612FNG**：STBY 高有效（PCB 默认硬件上拉，`HasSTBY=false`），
  `IN1/IN2` 真值表，20kHz PWM；`Stop()` 滑行、`Brake()` 短路刹车。
- 编码器闭环：`control.SpeedState`，50ms 周期，前馈 + 增量 PID + 斜率 +
  死区 + 堵转锁存；控制层输出 `PWML/PWMR`，`hw.ApplyDrive` 只按 PWM 驱动
  TB6612。`MaxPulsesL/R=370` 为估算值，必须实车标定。
- OLED 为 SSD1306 **整帧非阻塞 DMA**：水平寻址 `0x40+1024B`，
  DMA1_Channel6/I2C1_TX；DMA 忙时丢帧，不可用时回退阻塞 I2C。DMA 在途时
  其他 I2C 事务（PCA9685/MPU6050）必须先 `hw.i2cBusy()` 并跳过本拍；
  每 250ms 重绘、50ms 最小刷新间隔；UI 热路径零堆分配。
- 生产代码不得导入 `legacy/`；`pkg/` 只保留 `protocol` 与 `textfmt`。
- 上位机 canonical：`host/desktop`（Tkinter，含 `--self-test`）；`host/gui`
  为 legacy 参考；`host/bluetooth/btctl.py` 统一 HC-05 扫描/AT 配置/绑定/
  Ping 测试。
- 外设示例：`firmware/examples/{oled,ps2,motor,sonar,tracking,mpu6050,servo,encoder}`，
  可单独 `tinygo flash`，用于接线与方向/极性标定。

## 构建 / 烧录

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade

tinygo flash -target=bluepill ./firmware/akeman
tinygo flash -target=bluepill ./firmware/arcade
```

串口：UART1 @ 115200（帧格式见 [`docs/protocol.md`](docs/protocol.md)）；
SWD 调试（`board.DisableJTAG()` 关闭 JTAG、保留 SWD）。

## 测试

```bash
gofmt -l firmware pkg host

go test -count=1 \
  ./firmware/internal/control ./firmware/internal/comm ./pkg/protocol \
  ./pkg/textfmt ./firmware/internal/drivers/motor \
  ./firmware/internal/drivers/oled ./firmware/internal/drivers/oled/fb \
  ./firmware/internal/drivers/servo ./firmware/internal/drivers/mpu6050 \
  ./firmware/internal/drivers/ps2/buttons ./host/internal/link

go build ./host/ioctl ./host/pi4b ./host/gamepad
python3 -m py_compile host/desktop/*.py host/bluetooth/*.py host/gui/*.py
python3 host/desktop/main.py --self-test
python3 host/bluetooth/btctl.py --self-test
python3 -m unittest discover -s host/desktop -p 'test_*.py'
python3 -m unittest discover -s host/bluetooth -p 'test_*.py'
python3 -m unittest discover -s host/gui -p 'test_*.py'

# 全部外设示例（可选，单独产物到 /tmp）
scripts/build-examples.sh
```

两车固件都必须通过 `tinygo build`；纯包/驱动包必须通过 host `go test`。
当前基线：**207 个 Go 测试 + 33 个 Python 测试**全部通过；8 个示例
`tinygo build` 通过。

## 资源上限

预算：Flash ≤ 63,000B、RAM ≤ 12,288B（12KB）。

| 固件 | Flash（code+data） | RAM（data+bss） | Flash 余量 | 说明 |
|------|-------------------:|----------------:|-----------:|------|
| AkeMan | **37,940B** | **4,312B** | 25,060B | 完整功能 |
| Arcade | **34,420B** | **4,312B** | 28,580B | 简易车 |

说明：`-size short` 的 RAM 只统计 data+bss；`newHardware` 与 OLED `Device`
在 TinyGo 堆上（`Device` 约 2.1KB，含 1024B 显存 + 1025B 发送缓冲），
实际 RAM 估算约 **6.4KB**，仍低于 12,288B。两车都用 `time.Sleep` 截止时间
网格对齐 10ms 节拍（不用 `time.Ticker`，避免 `time.Time` 通道拉入
zoneinfo/格式化运行时）。新增功能前仍先评估 Flash/RAM 预算。

## 文档索引

| 文档 | 内容 |
|------|------|
| [`docs/README.md`](docs/README.md) | 文档总索引与唯一真相说明 |
| [`docs/analysis.md`](docs/analysis.md) | 现状架构、包职责、P0–P2 发现与资源基线 |
| [`docs/requirements.md`](docs/requirements.md) | 需求基线（HR/IF/FR/NFR/AC/OI） |
| [`docs/implementation.md`](docs/implementation.md) | 实现细节、时序、调参、故障排查 |
| [`docs/protocol.md`](docs/protocol.md) | 帧格式、CRC-8、命令/权限矩阵、遥测 |
| [`docs/hardware.md`](docs/hardware.md) | 两车引脚、I2C/UART、电机/传感器、供电 |
| [`docs/verification.md`](docs/verification.md) | 编译/测试记录、实车清单（未执行） |
| [`docs/known-limitations.md`](docs/known-limitations.md) | 未标定参数、待实车项与已知风险 |
| [`firmware/examples/README.md`](firmware/examples/README.md) | OLED/PS2/电机/超声/循迹/MPU/舵机/编码器实机示例 |
| [`host/desktop/README.md`](host/desktop/README.md) | canonical Tkinter 上位机 |
| [`host/bluetooth/Configuration.md`](host/bluetooth/Configuration.md) | HC-05 扫描/AT 配置/rfcomm/链路测试 |
| [`firmware/akeman/README.md`](firmware/akeman/README.md) | AkeMan 循环/按键/硬件映射 |
| [`firmware/arcade/README.md`](firmware/arcade/README.md) | Arcade 循环/按键/硬件映射 |
| [`host/README.md`](host/README.md) | desktop/ioctl/pi4b/蓝牙/gamepad 使用说明 |
| `docs/superpowers/` | 设计/计划过程（历史输入，不要求回填） |
| `docs/archive/` | 重写前文档快照（只供追溯） |

## 快速上手（上位机 Link）

完整 GUI：

```bash
python3 -m pip install -r host/desktop/requirements.txt
python3 host/bluetooth/btctl.py bind --mac <HC-05 MAC> --apply
python3 host/desktop/main.py --port /dev/rfcomm0
```

命令行单步：

```bash
go build -o /tmp/ioctl ./host/ioctl
/tmp/ioctl -port /dev/rfcomm0 mode link
/tmp/ioctl -port /dev/rfcomm0 arm 1
/tmp/ioctl -port /dev/rfcomm0 drive 40 10   # 固件锁存最后驱动
/tmp/ioctl -port /dev/rfcomm0 speedpid 500 800 0
/tmp/ioctl -port /dev/rfcomm0 maxpulses 370 370
/tmp/ioctl -port /dev/rfcomm0 closedloop 1  # 默认已开启
/tmp/ioctl -port /dev/rfcomm0 stop          # 立即停车并清锁存
```

驱动只在 Link + armed 时接受；固件锁存最后一条被接受的驱动，直到更新的
驱动、`Stop`、`SetReady`、模式切换/退出 Link 或 `LinkTimeoutMs`（默认
500ms；配置 ≤0 也回退 500ms，不会关闭超时）。进入 Link 只清除 `PS2Lost`，
`Disarmed`/`LinkLost` 等锁存保留；`SetReady(true)` 清除全部锁存并 arm。
舵机调参（`Steering.*`/`Sonar.SetServoAngle`）在 disarm 或 Link 时允许，
但不会让车辆运动。SELECT / `Stop` 永远急停并清主机舵机覆盖。Arcade 无
转向舵机/IMU，`Steering.*` 与 `IMU.ResetYaw` 返回 `UNSUPPORTED`；PID/速度环
增益须在 `0..10000`（×1000），`SetPulse` 线上 µs 会夹到标定范围。
`MaxPulses` 是满速直行 50ms 的编码器脉冲数，必须实车测量；首次烧录闭环
前请架起车轮或先 `closedloop 0`。
