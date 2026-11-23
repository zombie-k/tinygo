---
name: stm32-tinygo-car
description: Use when working on the STM32F103C8T6 TinyGo car firmware (firmware/akeman, firmware/arcade), including control logic, drivers, protocol, OLED, safety, tuning, or docs.
---

# STM32 TinyGo 双车固件技能

## 何时使用

- 修改 `firmware/akeman`、`firmware/arcade` 或其 `firmware/internal/*` 依赖。
- 改动控制/安全/循迹/避障/Link、协议、驱动、OLED、调参或相关文档。
- 需要构建、烧录、尺寸/测试检查，或排查实车问题。

不适用：`legacy/`、`host/gui`（legacy）与 `host/bluetooth/legacy/` 的维护
（只归档，不续命；新功能用 `host/desktop`、`host/bluetooth/btctl.py`）。

## 入口文件

| 文件 | 作用 |
|------|------|
| `firmware/akeman/main.go` | 启动、固定 10ms `Sleep` 网格、唯一 UART RX goroutine、主循环 |
| `firmware/akeman/config.go` | AkeMan `control.Config`、引脚、周期/通道常量 |
| `firmware/akeman/hardware.go` | 外设构造、`ReadInputs`、`ApplyDrive`、`ApplyAction`、`SendTelemetry`、`ServiceDisplay` |
| `firmware/akeman/ui.go` | 8 行 OLED，只写 framebuffer |
| `firmware/arcade/{main,config,hardware,ui}.go` | Arcade 对应实现（无 MPU/IR/转向舵机；同 AkeMan 的 `Sleep` 10ms 网格） |
| `firmware/internal/control` | 纯控制核心（安全门、模式、混控、PID、循迹、避障、Link、编码器速度环） |
| `firmware/internal/comm` | 纯命令处理/权限/应答/动作（含速度环 0x05–0x07） |
| `firmware/internal/drivers/motor` | TB6612FNG（20kHz、STBY 可选、Stop/Brake）+ 纯 `Normalize/Direction/Duty` |
| `firmware/internal/drivers/oled` | SSD1306 整帧 DMA（DMA1_Channel6/I2C1_TX）+ 阻塞回退 |
| `pkg/protocol` | 帧/CRC/命令/遥测/mailbox（固件与 host 共用） |
| `host/desktop` | canonical Tkinter 上位机：驾驶/调参/日志/CSV/曲线/`--self-test` |
| `host/bluetooth/btctl.py` | HC-05 串口/AT 扫描/配置/rfcomm/Ping 链路测试 |
| `firmware/examples/*` | OLED/PS2/TB6612/超声/循迹/MPU/舵机/编码器实机示例 |

## 构建 / 烧录 / 测试

```bash
# 构建 + 尺寸
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade

# 纯包 host 测试
go test -count=1 \
  ./firmware/internal/control ./firmware/internal/comm \
  ./pkg/protocol ./pkg/textfmt \
  ./firmware/internal/drivers/motor \
  ./firmware/internal/drivers/oled ./firmware/internal/drivers/oled/fb \
  ./firmware/internal/drivers/servo ./firmware/internal/drivers/mpu6050 \
  ./firmware/internal/drivers/ps2/buttons ./host/internal/link

# 上位机
go build ./host/ioctl ./host/pi4b ./host/gamepad
python3 -m py_compile host/desktop/*.py host/bluetooth/*.py host/gui/*.py
python3 host/desktop/main.py --self-test
python3 host/bluetooth/btctl.py --self-test
python3 -m unittest discover -s host/desktop -p 'test_*.py'
python3 -m unittest discover -s host/bluetooth -p 'test_*.py'
python3 -m unittest discover -s host/gui -p 'test_*.py'

# 外设示例（单外设实机）
scripts/build-examples.sh

# 烧录（SWD，一次一辆车）
tinygo flash -target=bluepill ./firmware/akeman
tinygo flash -target=bluepill ./firmware/arcade
```

预算：Flash ≤63,000B、RAM ≤12,288B。最终实测：AkeMan 37,736/4,316（余量
25,264），Arcade 34,216/4,316（余量 28,784）。`-size short` 不计 TinyGo
堆上的 OLED `Device`（约 2.1KB），实际 RAM 估算约 6.4KB。两车均用
`Sleep` 10ms 网格。测试基线 207 Go + 33 Python；8 个外设示例通过
`scripts/build-examples.sh` 构建。

## 架构地图

```
host/desktop, host/bluetooth, host/ioctl, host/pi4b, host/gamepad -> pkg/*
firmware/examples/* -> firmware/internal/drivers/*, board
firmware/{akeman,arcade} -> firmware/internal/*
  ├─ board   (machine)     引脚真相（含 TB6612 STBY）、DisableJTAG
  ├─ control (纯)          模式/安全/混控/PID/循迹/避障/Link/速度环
  ├─ comm    (纯)          protocol -> State/Reply/Action、权限
  └─ drivers (machine)     motor(TB6612)/tracking/ultrasonic/mpu6050/
                           encoder/ps2/oled(DMA)/servo/dwt
```

- 依赖单向；`control`/`comm`/`pkg/protocol`/`pkg/textfmt` 不导入
  `machine`/`time`/驱动，时间以 `nowMs int64` 注入。
- 两车不合并底盘算法：AkeMan `AckermannMix` + ch0 舵机；Arcade
  `ArcadeMix` 差速。差异放各自 `config.go`。
- 生产禁止导入 `legacy/`；`pkg/` 只允许 `protocol`/`textfmt`。

## 安全门（硬性）

1. 单 10ms 环、单硬件所有者：初始化完成后，运行时只有主循环碰
   I2C/电机/舵机并写 UART；RX goroutine 只 `Decoder.Feed` + `mailbox.Push`。
2. 所有**电机**输出经 `control.ApplySafety` → `hw.ApplyDrive`（唯一电机
   驱动写入点，写 `PWML/PWMR`）；主机舵机定位走 `hw.ApplyAction`。只有
   `Armed && !Failsafe` 才运动，否则电机 `Stop()`、转向中位、声呐 90°。
   模式/FSM/坦克转向不得直接写执行器。
   速度环在安全门之后：50ms 新编码器样本推进，目标取安全门后的轮速；
   堵转锁存时撤销武装并锁存 `FailsafeStall`，必须 START/SetReady 清除。
3. `PS2` 连续 3 次失败（约 150ms）锁存 `PS2Lost`；Link 无驱动超过
   `LinkTimeoutMs`（默认 500ms；≤0 也回退 500ms，永不关闭）锁存
   `LinkLost` 并退回 Manual；SELECT/`Stop` 永远急停并锁存 `Disarmed`。
4. 进入 Link 只清 `PS2Lost`；`SetReady(true)` 清全部锁存并 arm。非法模式号
   （>3）回退 Manual 并锁存 `FailsafeModeChange`，但只经控制 API/测试兜底
   可达（生产 host 对 >3 回 `BAD_PARAM`，PS2 只发合法模式）；
   `FailsafeProtocol` 预留。
5. 上电 disarmed、非 failsafe；无手柄不算 failsafe；恢复后不自动 arm。
6. 主机被拒绝的命令不改变 `control.State`；只有 `control.SetMode` 回退。
7. 车型能力先于权限：Arcade 的 `Steering.*`/`IMU.ResetYaw` 返回
   `UNSUPPORTED`；PID 增益 `0..10000`；`SetPulse` 线上 µs 夹到标定范围；
   Status bit4=`HasIMU` 能力（host 显示 `imu_cap`；遥测 bit4 才是 IMU 健康
   `imu`），bit3 恒 0。
8. OLED 整帧 DMA：水平寻址 `0x40+1024B`，DMA1_Channel6/I2C1_TX；
   上电先 `oled.RecoverI2C(PB6/PB7)` 做 9 时钟总线恢复；250ms 重绘、
   50ms 最小刷新间隔、DMA 忙丢帧；启动 100ms 未完成/不可用时回退阻塞；
   5 次失败关闭。DMA 在途时其他 I2C 事务必须先查 `hw.i2cBusy()` 并跳过。
9. 驱动硬性：编码器定时器/引脚不匹配启动 panic；**TB6612** 默认 20kHz、
   STBY 高有效（`HasSTBY=false` 硬件上拉）、Stop=滑行/Brake=短路、PWM
   Configure/Channel 失败 panic；超声 `Take()` 关中断单次消费；PS2 类型
   按 `DS2_*` 映射；DWT 解锁写 `0xE0001FB0`（M3 通常忽略）。
10. 速度环量程 `MaxPulsesL/R` 默认 370，必须实车标定；编码器增量每 50ms
    只读一次，遥测复用缓存，不得重复 `Get()`。首次烧录闭环前架起车轮或
    `closedloop 0`。

## 常见故障（速查）

| 现象 | 先查 |
|------|------|
| 行驶中停车/`PS2Lost` | 3 次坏包约 150ms 锁存；供电/振动/接线；重新 START |
| OLED 冻结、I2C 卡死 | 3.3V/共地/上拉/线长；断电重启；必要时降到 100kHz |
| OLED 全黑 | 0x3C、PB6/PB7、上拉；连续 5 次失败会关闭显示 |
| 超声一直 `--`/`0xFFFF` | DWT 日志、Trig PB10/Echo PB11、5V、4m 外无回波 |
| 舵机堵转/发热 | 机械端点/trim/连杆；断电；调 `TrimNs`，不要改 Min/Max 硬顶 |
| 电机不转 | TB6612 `STBY` 是否为高（`HasSTBY` 配置）；PWM 20kHz/通道；电池；先 `closedloop 0` 排除速度环 |
| 闭环速度不稳/堵转锁存 | 先标定 `MaxPulses` 与 `EncoderSign`；检查 `StallPWM/StallCycles` 与机械阻力；OLED 显示 `CL:`/`Stall` |
| 显示刷新慢或 I2C 卡 | DMA 在途时是否漏查 `hw.i2cBusy()`；看 `Busy()` 超时回退；3.3V/上拉/线长 |
| 蓝牙 AT 无响应 | `btctl.py doctor`；TX/RX 交叉、KEY 拉高并重新上电、慢闪、38400/行结束符 |
| 蓝牙 SPP 无响应 | `btctl.py bind --mac ... --apply`；`link-test --port /dev/rfcomm0`；STM32 115200/Ping |
| Arcade 构建接近 Flash 上限 | 余量 28,784B；仍用 `-size short`；精简字符串/抽象 |
| Link 一冲一停（旧版） | 固件已锁存最后驱动；只有 Drive/Wheel、`SetMode(Link)`、`SetReady(true)` 刷新保活（`LinkTimeoutMs` 默认 500ms），Ping/Status/调参不保活 |
| 上电即 panic（编码器/电机） | 编码器引脚与定时器不匹配，或 PWM Configure/Channel 失败；查 `board` 与接线 |
| Tracking1/2/3 恒 0 | 未调用 `board.DisableJTAG()`（PA15/PB3/PB4） |
| 循迹方向反 | 先改 `LineOrder`，不要改 PID 符号 |

## References

- [references/pins.md](references/pins.md) — 两车引脚、Tracking5、I2C/UART/定时器
- [references/protocol.md](references/protocol.md) — 帧/CRC/命令/遥测/权限/golden
- [references/tuning.md](references/tuning.md) — PID/trim/YawSign/阈值/扫描/线序
- [references/troubleshooting.md](references/troubleshooting.md) — 失联/I2C/OLED/超声/舵机/Flash

## 完整文档

`docs/README.md`（索引）、`docs/analysis.md`、`docs/requirements.md`、
`docs/implementation.md`、`docs/protocol.md`、`docs/hardware.md`、
`docs/verification.md`、`docs/known-limitations.md`；上位机/蓝牙见
`host/desktop/README.md`、`host/bluetooth/Configuration.md`；外设示例见
`firmware/examples/README.md`。参数默认值未实车验证；没有实车证据不得
声称已调好。
