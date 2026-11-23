# CLAUDE.md — STM32F103C8T6 TinyGo 双车固件

本仓库是 **TinyGo 嵌入式固件 + Go/Python 上位机**：两辆 PCB V2 小车
（AkeMan / Arcade）+ 共享协议包。目标 MCU STM32F103C8T6（Blue Pill，64KB
Flash / 20KB RAM），TinyGo 0.44.0 / `-target=bluepill`。

**唯一真相**：`docs/` 下的 canonical 文档 + 当前代码。`legacy/`、
`docs/archive/`、`docs/superpowers/` 只用于追溯，不得作为改代码依据。

## 正式入口

| 入口 | 定位 |
|------|------|
| `firmware/akeman` | 完整车：Manual/Tracker/Auto/Link；Ackermann 混控 + ch0 转向舵机、MPU6050、前向双 IR、编码器、超声扫描 |
| `firmware/arcade` | 简易车：Manual/Tracker/Link（默认 Tracker）；Arcade 混控；无转向舵机、无 IMU、无 IR |

两个入口都只做“硬件装配 + 单 10ms 主循环”。

## 架构与依赖（单向）

| 路径 | 职责 | 边界 |
|------|------|------|
| `firmware/{akeman,arcade}/{main,config,hardware,ui}.go` | 启动、节拍、外设构造、执行器、OLED 画面 | 只装配与调度，不实现控制算法 |
| `firmware/internal/board` | 引脚真相（`Akeman`/`Arcade`，含 TB6612 STBY）、`DisableJTAG()` | 导入 `machine` 及底层 `runtime/volatile`/`unsafe`（`jtag.go`） |
| `firmware/internal/control` | 模式/安全/混控/PID/循迹/避障/Link/**编码器速度环** | **纯包**：不导入 `machine`/`time`/驱动 |
| `firmware/internal/comm` | 协议命令 → 状态/应答/动作、权限（含速度环 0x05–0x07） | **纯包**：只依赖 `control`、`pkg/protocol` |
| `firmware/internal/drivers/*` | motor(TB6612)/tracking/ultrasonic/mpu6050/encoder/ps2/oled(DMA)/servo/dwt | 只做电气读写，不导入两车入口 |
| `pkg/protocol`、`pkg/textfmt` | 帧/CRC/命令/遥测/mailbox；格式化 | 纯包，固件与 host 共用，可 `go test` |
| `host/*` | `desktop`（canonical GUI）、`ioctl`、`pi4b`、`gamepad`、`bluetooth/btctl.py`、legacy `gui` | 只依赖 `pkg/*`，不导入 `firmware/*` |
| `firmware/examples/*` | 单外设实机示例（OLED/PS2/TB6612/超声/循迹/MPU/舵机/编码器） | 只用于接线/标定/冒烟，不是生产入口 |
| `legacy/` | 历史快照（含旧 `pkg/*`、`sensor/*`） | **生产禁止导入**，不得当权威实现；不保证可编译 |

依赖方向：`host -> pkg/*`；`firmware/{cars} -> firmware/internal/* -> machine`。
`control`/`comm`/`pkg/protocol`/`pkg/textfmt` 不导入 `machine`/`time`；时间以
`nowMs int64` 注入。

## 构建 / 测试 / 烧录

```bash
# 两车构建 + 尺寸（Flash ≤63,000B、RAM ≤12,288B）
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade

# 纯包 host 测试（207 个 Go 测试；Python 33 个）
go test -count=1 \
  ./firmware/internal/control \
  ./firmware/internal/comm \
  ./pkg/protocol \
  ./pkg/textfmt \
  ./firmware/internal/drivers/motor \
  ./firmware/internal/drivers/oled \
  ./firmware/internal/drivers/oled/fb \
  ./firmware/internal/drivers/servo \
  ./firmware/internal/drivers/mpu6050 \
  ./firmware/internal/drivers/ps2/buttons \
  ./host/internal/link

# 上位机
go build ./host/ioctl ./host/pi4b ./host/gamepad
python3 -m py_compile host/desktop/*.py host/bluetooth/*.py host/gui/*.py
python3 host/desktop/main.py --self-test
python3 host/bluetooth/btctl.py --self-test
python3 -m unittest discover -s host/desktop -p 'test_*.py'
python3 -m unittest discover -s host/bluetooth -p 'test_*.py'
python3 -m unittest discover -s host/gui -p 'test_*.py'

# 外设示例（可选，全部构建到 /tmp）
scripts/build-examples.sh

# 烧录（SWD，一次一辆车）
tinygo flash -target=bluepill ./firmware/akeman
tinygo flash -target=bluepill ./firmware/arcade
```

## 不可违反的规则

1. **单环、单硬件所有者**：初始化完成后，运行时只有 10ms 主循环访问
   电机/舵机/I2C；唯一 UART RX goroutine 只 `Decoder.Feed` + `mailbox.Push`，
   不写 UART、不碰硬件；运行时唯一 UART 写者是主循环（启动配置/MPU 校准/
   启动日志都在进环前完成）。
2. **安全门与速度环**：任何电机输出必须经 `control.ApplySafety` 和
   `hw.ApplyDrive`（唯一电机驱动写入点，写 `DriveFrame.PWML/PWMR`）；主机
   舵机定位走 `hw.ApplyAction`（同样先过权限/安全门）。只有
   `Armed && !Failsafe` 才输出运动，否则电机 `Stop()`、转向中位、声呐 90°。
   模式/FSM 不得直接写执行器。
   速度环在 `control.Update` 内：目标取安全门后的 `Left/Right`，每 50ms
   新编码器样本推进 `SpeedState`，输出经同一安全门；堵转锁存时控制层
   撤销武装并置 `FailsafeStall`，必须 START/SetReady 清除。
   PS2 连续 3 次失败（约 150ms）→ `PS2Lost`；Link 无驱动超过
   `LinkTimeoutMs`（默认 500ms；≤0 仍回退 500ms，不会关闭）→ `LinkLost`；
   进入 Link 只清 `PS2Lost`，`Disarmed`/`LinkLost`/`Stall` 等锁存保留；
   `SetReady(true)` 清全部锁存并 arm；SELECT / `Stop` 永远急停并锁存
   `Disarmed`。
3. **显示/I2C**：生产 OLED 用 `drivers/oled` 的**整帧非阻塞 DMA**
   （SSD1306 水平寻址，`0x40 + 1024B`，DMA1_Channel6/I2C1_TX）；每 250ms
   重绘，最多每 50ms 启动一帧，DMA 忙时丢帧；DMA 不可用/超时自动回退
   阻塞 I2C（约 23ms）。连续 5 次发送失败关闭显示。**DMA 在途时
   `Device.Busy()` 必须为真，所有共享 I2C 访问（PCA9685/MPU6050）必须先
   检查 `hw.i2cBusy()` 并跳过本拍**；`ui.Draw` 只写 framebuffer。
   禁止旧 `oleddma`/`i2cbus` 方案与中断刷屏。
4. **纯包边界**：`control`/`comm`/`pkg/protocol`/`pkg/textfmt` 不导入
   `machine`/`time`/驱动；热路径禁止堆分配；文本用 `pkg/textfmt`，不用
   `strconv`/`fmt`。
5. **两车算法不合并**：共享的是纯函数与协议；AkeMan Ackermann+舵机、
   Arcade 差速混控的驾驶策略各自保留，车差异放各自 `config.go`。
6. **引脚只信 `firmware/internal/board`**：Tracking5 AkeMan=PC1、
   Arcade=PC14；不要未核对就改。
7. **禁止导入** `legacy/` 到生产路径；`pkg/` 只允许 `protocol`/`textfmt`；
   旧 22 字节协议已废弃。`host/desktop` 是唯一 canonical 上位机，
   `host/gui` 仅 legacy；`host/bluetooth/btctl.py` 是唯一蓝牙入口。
   `firmware/examples` 不参与两车生产构建。
8. **资源**：Flash ≤63,000B、RAM ≤12,288B。最终实测 AkeMan 37,736B
   （`-size short`；bss 4,316B），Arcade 34,216B（bss 4,316B）。TinyGo 把
   `newHardware`/OLED `Device` 放堆上，`-size short` 不计 OLED 的约 2.1KB
   显存+发送缓冲；按 `unsafe.Sizeof` 估算两车实际 RAM ≈6.4KB，仍低于
   12,288B。两车都用 `Sleep` 10ms 网格，OI-10 已关闭。仍不要为抽象/日志/
   字符串随意增加 Flash，新功能先评估预算。少引入第三方依赖。
9. **车型能力**：Arcade `HasSteeringServo=false` 时 `Steering.SetAngle/
   SetPulse/Center` 返回 `UNSUPPORTED`；`HasIMU=false` 时 `IMU.ResetYaw`
   返回 `UNSUPPORTED`。PID 增益必须 `0..10000`（×1000），否则
   `BAD_PARAM`；`SetPulse` 线上 µs 夹到标定舵机范围。Status bit4 表示
   `HasIMU` 能力（host `status` 显示 `imu_cap`；遥测 bit4 才是 IMU 健康
   `imu`），bit3 恒 0。速度环 `SetSpeedPID/SetClosedLoop/SetMaxPulses`
   同为 PermTune（未武装或 Link），量程必须 >0。
10. **驱动硬性**：编码器校验 TIM1=PA8/PA9、TIM2=PA0/PA1（可交换）、
    TIM3=PA6/PA7、TIM4=PB6/PB7，不匹配启动 panic；**TB6612** 在 PWM
    Configure/Channel 失败时启动 panic，默认 20kHz，STBY 高有效
    （`HasSTBY=false` 表示硬件上拉）；超声 `Take()` 在关中断临界区内
    单次消费；PS2 手柄类型按 `DS2_*` 原始值映射；DWT 解锁写
    `0xE0001FB0`（M3 通常忽略，失败只降级）。
11. **编码器闭环**：50ms 周期，`MaxPulsesL/R` 默认 370（JBG520 估算）**必须
    实车标定**；`EncoderSign`/PID/量程改动后重做 A7–A9（旧称 HW-13..HW-16）。编码器增量
    每 50ms 只读一次，速度环与遥测共用；不得在遥测路径再调 `Get()`。
    闭环默认开启；首次烧录必须架起车轮或先 `closedloop 0`。
12. **不声称已调参/已验证**：PID、trim、`YawSign`、`LineOrder`、阈值、
    `MaxPulses` 均为默认值；没有实车证据不得写“已调好/已验证”。实车结果
    只记录到 `docs/verification.md`。

## 改动与验证流程

1. 先读 `docs/README.md`，从 `firmware/<car>` 入口沿真实 import 链追踪。
2. 改共享代码 → 两车都构建；只改单车 → 至少构建该车；改纯包 → 跑对应
   `go test`；改 host → `go build` + Python 测试。
3. `-size short` 必须仍在上限内；检查 Arcade 余量。
4. 同步更新受影响 canonical 文档（`analysis`/`requirements`/
   `implementation`/`protocol`/`hardware`/`verification`）。
5. 不删除 `legacy/`/实验内容；不确定的旧文件移动到 `legacy/` 或标注，不静默删除。

## 文档索引

| 文档 | 用途 |
|------|------|
| `docs/README.md` | 文档总索引与唯一真相声明 |
| `docs/analysis.md` | 当前架构、P0/P1/P2、资源基线 |
| `docs/requirements.md` | HR/IF/FR/NFR/AC/OI 需求基线 |
| `docs/implementation.md` | 启动/循环/算法/调参/排障 |
| `docs/protocol.md` | 帧/CRC/命令/遥测/权限矩阵 |
| `docs/hardware.md` | 引脚/I2C/UART/电机/传感器/供电 |
| `docs/verification.md` | 编译/测试/资源/实车清单（未实车验证） |
| `docs/known-limitations.md` | 待实车验证、未标定参数与已知风险总表 |
| `firmware/examples/README.md` | 单外设实机示例与接线判据 |
| `host/desktop/README.md` | canonical 上位机协议/操作说明 |
| `host/bluetooth/Configuration.md` | HC-05 AT 配置、绑定与链路测试 |

Claude Code 规则与技能：`.claude/rules/stm32-firmware.md`、
`.claude/commands/build-cars.md`、`.claude/skills/stm32-tinygo-car/SKILL.md`。
