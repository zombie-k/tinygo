---
name: stm32-tinygo-car
description: Use when working on the STM32F103C8T6 TinyGo car firmware (firmware/akeman, firmware/arcade), including control logic, drivers, protocol, OLED, safety, tuning, or docs.
---

# STM32 TinyGo 双车固件技能

## 何时使用

- 修改 `firmware/akeman`、`firmware/arcade` 或其 `firmware/internal/*` 依赖。
- 改动控制/安全/循迹/避障/Link、协议、驱动、OLED、调参或相关文档。
- 需要构建、烧录、尺寸/测试检查，或排查实车问题。

不适用：`legacy/`、`host/gui/simulator.py` 等历史代码的维护（只归档，不续命）。

## 入口文件

| 文件 | 作用 |
|------|------|
| `firmware/akeman/main.go` | 启动、固定 10ms `Sleep` 网格、唯一 UART RX goroutine、主循环 |
| `firmware/akeman/config.go` | AkeMan `control.Config`、引脚、周期/通道常量 |
| `firmware/akeman/hardware.go` | 外设构造、`ReadInputs`、`ApplyDrive`、`ApplyAction`、`SendTelemetry`、`ServiceDisplay` |
| `firmware/akeman/ui.go` | 8 行 OLED，只写 framebuffer |
| `firmware/arcade/{main,config,hardware,ui}.go` | Arcade 对应实现（无 MPU/IR/转向舵机，`time.Ticker` 主循环） |
| `firmware/internal/control` | 纯控制核心（安全门、模式、混控、PID、循迹、避障、Link） |
| `firmware/internal/comm` | 纯命令处理/权限/应答/动作 |
| `pkg/protocol` | 帧/CRC/命令/遥测/mailbox（固件与 host 共用） |

## 构建 / 烧录 / 测试

```bash
# 构建 + 尺寸
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade

# 纯包 host 测试
go test -count=1 \
  ./firmware/internal/control ./firmware/internal/comm \
  ./pkg/protocol ./pkg/textfmt \
  ./firmware/internal/drivers/oled/fb ./firmware/internal/drivers/servo \
  ./firmware/internal/drivers/mpu6050 ./firmware/internal/drivers/ps2/buttons

# 上位机
go build ./host/ioctl ./host/pi4b ./host/gamepad
python3 -m unittest discover -s host/gui -p 'test_*.py'

# 烧录（SWD，一次一辆车）
tinygo flash -target=bluepill ./firmware/akeman
tinygo flash -target=bluepill ./firmware/arcade
```

预算：Flash ≤63,000B、RAM ≤12,288B。Arcade 余量仅 592B。

## 架构地图

```
host/* -> pkg/protocol, pkg/textfmt
firmware/{akeman,arcade} -> firmware/internal/*
  ├─ board   (machine)     引脚真相、DisableJTAG
  ├─ control (纯)          模式/安全/混控/PID/循迹/避障/Link
  ├─ comm    (纯)          protocol -> State/Reply/Action、权限
  └─ drivers (machine)     motor/tracking/ultrasonic/mpu6050/
                           encoder/ps2/oled/servo/dwt
```

- 依赖单向；`control`/`comm`/`pkg/protocol`/`pkg/textfmt` 不导入
  `machine`/`time`/驱动，时间以 `nowMs int64` 注入。
- 两车不合并底盘算法：AkeMan `AckermannMix` + ch0 舵机；Arcade
  `ArcadeMix` 差速。差异放各自 `config.go`。
- 生产禁止导入 `legacy/`、根目录旧 `pkg/`（`protocol`/`textfmt` 除外）、
  `sensor/`、`firmware/compilecheck`。

## 安全门（硬性）

1. 单 10ms 环、单硬件所有者：初始化完成后，运行时只有主循环碰
   I2C/电机/舵机并写 UART；RX goroutine 只 `Decoder.Feed` + `mailbox.Push`。
2. 所有输出经 `control.ApplySafety` → `hw.ApplyDrive`；只有
   `Armed && !Failsafe` 才运动，否则电机 `Stop()`、转向中位、声呐 90°。
   模式/FSM/坦克转向不得直接写执行器。
3. `PS2` 连续 3 次失败（约 150ms）锁存 `PS2Lost`；Link 500ms 无驱动锁存
   `LinkLost` 并退回 Manual；SELECT/`Stop` 永远急停并锁存 `Disarmed`。
4. 上电 disarmed、非 failsafe；无手柄不算 failsafe；恢复后不自动 arm。
5. 主机被拒绝的命令不改变 `control.State`；只有 `control.SetMode` 回退。
6. OLED 页级阻塞：250ms 重绘、20ms 最多 1 页、5 次失败关闭；禁止 DMA/
   中断刷屏/总线仲裁；事务有界，运行时只在主循环。

## 常见故障（速查）

| 现象 | 先查 |
|------|------|
| 行驶中停车/`PS2Lost` | 3 次坏包约 150ms 锁存；供电/振动/接线；重新 START |
| OLED 冻结、I2C 卡死 | 3.3V/共地/上拉/线长；断电重启；必要时降到 100kHz |
| OLED 全黑 | 0x3C、PB6/PB7、上拉；连续 5 次失败会关闭显示 |
| 超声一直 `--`/`0xFFFF` | DWT 日志、Trig PB10/Echo PB11、5V、4m 外无回波 |
| 舵机堵转/发热 | 机械端点/trim/连杆；断电；调 `TrimNs`，不要改 Min/Max 硬顶 |
| Arcade 构建超 Flash | 余量 592B；`-size short`；精简字符串；评估 `Sleep` 网格（OI-10） |
| Link 一冲一停 | 驱动不跨拍锁存；主机需 ≥20Hz 持续发送 |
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
`docs/verification.md`。参数默认值未实车验证；没有实车证据不得声称已调好。
