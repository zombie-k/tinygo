# CLAUDE.md

本仓库是两台基于 STM32F103C8T6（Blue Pill）的 TinyGo 小车固件。

## 项目事实

- 模块路径：`github.com/zombie-k/tinygo`
- 入口（两车独立编译、独立烧录）：
  - `app/stm32/akeman`：前轮转向舵机 + 后轮差速（阿克曼）+ MPU6050 + 自动避障
  - `app/stm32/arcade`：左右轮差速
- 共享纯逻辑：`pkg/car`（运动学/模式/避障/速度环）与 `pkg/protocol`（v1 协议）；两者不得导入 `machine`，可在电脑上直接测试。
- 驱动层：根目录 `drivers/`（不是 `pkg/drivers`），每个包分“接口 + 纯逻辑 + `//go:build tinygo` 硬件实现”：
  - `drivers/motor`：`Driver`（`SetSpeed`/`Stop`/`Brake`）、纯 `Normalize`/`Duty`、TB6612FNG（`tb6612.go`，`//go:build tinygo`）。
  - `drivers/tracking`：`Sensor`/`Reading`、纯 `Compute`（权重 200/100/0/-100/-200）、`Digital` 5 路实现。
  - `drivers/sonar`：`Sensor`/`Reading`、纯 `PulseNanosToMM`/`Median3`/`ValidMM`（>0..4000mm）、HCSR04 DWT 中断实现。
  - `drivers/imu`：`Sensor`/`Sample`、纯 `YawIntegrator`（死区/dt 截断/符号）、MPU6050 实现；内部用 int64 `UnixNano`，**不要**给结构体加 `time.Time` 字段（会拉起 TinyGo 接口反射/tzdata 链）。
  - `drivers/gamepad`：`Gamepad`/`Buttons`/`Axis`、纯 `Decode`/`StickPercent`/`Down`/`Pressed`、PS2 位操作实现；摇杆 ±90，死区 118..138。
  - `drivers/oled`：包名 `oled`，`Screen` 接口与 SSD1306；1024 字节显存双缓冲，`Flush` 通过 DMA1_Channel6/I2C1_TX 非阻塞发送，DMA 不可用时回退阻塞 I2C；`Display` 是兼容别名。DMA 忙时新帧丢弃，`Wait()` 等待收尾。
  - 允许使用接口（便于主机侧替换/测试），但接口会带运行时元数据；每次改动报告 `-size short`，Flash 增长异常时先查接口/反射依赖。
- 调度：两车都用 `pkg/dwt.NewTicker(10_000)`（参数单位微秒，即 10ms）驱动主循环，并带 DWT 失效保护。任务划分：10ms 基础 / 20ms 控制 / 50ms 输入、声呐、速度环 / 100ms 遥测 / 250ms OLED。
- 编码器闭环：`pkg/car/speed.go`，50ms 周期，默认开启；目标轮速 -100..100%，增量 PID + 前馈 + 斜率限制 + 堵转保护；`MaxPulsesL/R` 默认 370（JBG520 估算），**必须实车标定**。
- TB6612：STBY 高有效；默认 `HasSTBY=false`（STBY 硬件拉高），接 GPIO 时填 `STBY` 并置 true；PWM 默认 20kHz（`MotorPeriodNs=50_000`，旧 L298N 为 100Hz）；`Stop()`=滑行、`Brake()`=短路刹车。
- 最终尺寸（`-size short`，驱动层重写后）：akeman Flash 43,580 / RAM 7,000；arcade Flash 37,212 / RAM 6,992。
- 协议：UART1 115200 8N1，协议 v1；`Steering.SetPulse` 载荷单位为微秒；Link 超时 500ms；闭环命令 `Chassis.SetSpeedPID(0x05)`、`SetClosedLoop(0x06)`、`SetMaxPulses(0x07)`。
- 上位机：规范 GUI 为 `host/desktop`（Tkinter；`protocol.py` 是唯一 Python 协议实现，`client.py` 负责 pyserial 读线程/事件队列，`app.py` 为界面，`main.py` 支持 `--self-test`/`--list-ports`/`--port`/`--baud`）；依赖 Python 系统 `tkinter`、`pyserial>=3.5`、`matplotlib>=3.5`。`host/gui` 为 legacy 参考，其脚本复用 `host/desktop/protocol.py`；新功能只改 `host/desktop`。
- 归档：`archive/` 保存旧工程代码（含 `archive/host/pi4b`、`archive/host/gamepad`、`archive/test/`、`archive/terminal/`、`archive/pkg/ioctrl` 等），保留原相对路径且不参与构建。旧驱动路径已归档：`archive/sensor/motor/l298n.go`、`archive/sensor/tracking/track.go`、`archive/sensor/ultrasonic/hcsr04.go`、`archive/sensor/mpu6050/*`、`archive/pkg/remote/playstation.go`、`archive/pkg/display/oled.go`；活跃代码不再导入 `sensor/*`、`pkg/remote`、`pkg/display`，请用 `drivers/*`。新控制请用 `host/ioctrl` 或 `host/desktop`（`host/gui` 为 legacy）。
- 文档：`docs/requirements.md`、`docs/implementation.md`、`docs/protocol.md`、`docs/hardware.md`、`docs/verification.md`、`docs/known-limitations.md`。

## 黄金命令

```bash
# 纯逻辑测试（含驱动层纯逻辑，必须全部 PASS；共 73 项）
go test ./drivers/... ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link

# 两车尺寸构建
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade

# 烧录
tinygo flash -target=bluepill ./app/stm32/akeman
tinygo flash -target=bluepill ./app/stm32/arcade

# 上位机 CLI、Python 语法检查与桌面协议自检
go build -o ./ioctrl ./host/ioctrl
python3 -m py_compile host/desktop/*.py host/gui/*.py  # host/gui 为 legacy，仅做语法检查
python3 host/desktop/main.py --self-test
```

> `host/desktop` 需要系统 `tkinter` 与 pip 包 `pyserial`、`matplotlib`。PyPI 上的 `serial` 0.0.97 是无关库；若 `serial.tools` 缺失，安装 `pyserial`。

## 硬约束

- akeman Flash 不得超过 63,000 字节（当前 43,580）；arcade 不得超过 62,000 字节（当前 37,212）；两车 RAM ≤12,288（当前 7,000 / 6,992）。每次改动报告 `-size short`。
- `pkg/car`、`pkg/protocol` 与 `drivers/*` 的纯逻辑文件（无 `//go:build tinygo`）不得导入 `machine`；控制与协议路径不得堆分配。接口抽象允许使用，但必须实测 Flash（见“常见陷阱”）。
- 两车独立编译、独立烧录；不得引入 `Board` 抽象或按车构建标签；`pkg/tool/utils.go` 使用 `//go:build tinygo` 以便主机侧 `go test` 编译。
- 不修改 `archive/`（仅历史参考，不参与构建）；混合包中的遗留文件见 `archive/README.md`。
- 编码器闭环默认开启；首次烧录必须架起车轮或先 `closedloop 0`，未标定前不得声称速度稳定。
- 速度环周期固定 50ms；`MaxPulsesL/R`、`EncoderSign`、`speedpid` 变更后必须重新做 HW-13..HW-16。
- 所有新增/修改的 Go 文件必须 `gofmt`；注释/文档用中文，标识符用英文。
- 所有活跃代码（`app/`、`pkg/`、`drivers/`、`host/`）必须有中文包注释、函数/类型注释；算法、公式、时序、协议字段、状态机和安全门控必须解释原理与变量，不能只写“做什么”。`archive/` 历史代码不要求。
- 测试文件也应有中文注释，说明每个用例锁定的行为/公式/边界；新增算法必须同时补纯逻辑测试。
- 控制参数未经实车验证，不得声称“已调好”。

## 注释风格（强制）

每份活跃代码按“先全局、后细节”组织，避免只有零散行内注释：

1. **文件顶部**：模块职责 + 一张全局表/图（协议帧、状态机、时序、寄存器、公式、数据流）。
2. **常量/配置**：写清单位、范围、默认值、与硬件/周期的关系。
3. **函数/方法**：目的、输入输出、单位、边界条件、失败/超时语义。
4. **算法**：写出公式、变量含义、为什么这样设计；状态机画转移表；协议画字节偏移表；时序画 ASCII 波形。
5. **测试**：说明该用例锁定哪个行为/公式/边界，而不是重复函数名。
6. 不写“把变量设为 X”这类复述；解释“为什么/约束/代价”。

`pkg/protocol/protocol.go`、`pkg/car/speed.go`、`pkg/car/avoid.go`、`drivers/sonar/hcsr04.go`、`drivers/oled/dma.go`、`host/desktop/app.py` 是参考样例。

## 改动工作流

1. 先读 `docs/requirements.md` 与 `docs/implementation.md` 的相关章节。
2. 纯逻辑改动先在 `pkg/car` / `pkg/protocol` / `drivers/*` 的纯逻辑文件写失败测试，再实现、再跑 `go test`。
3. 硬件相关改动同步更新 `docs/hardware.md` 与 `docs/verification.md` 清单。
4. 改完执行：
   - `gofmt -l drivers pkg/car pkg/protocol pkg/pid pkg/tool app/stm32 host/link host/ioctrl`
   - `python3 -m py_compile host/desktop/*.py host/gui/*.py`（`host/gui` 为 legacy）
   - `python3 host/desktop/main.py --self-test`
   - `go test ./drivers/... ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link`
   - 两车 `tinygo build -size short`。
5. 记录 Flash/RAM；超限按设计规格第 11 节（`docs/superpowers/specs/2026-11-22-stm32f103-tinygo-car-refactor-design.md`）的降级顺序处理。
6. 涉及协议时同步 `pkg/protocol`、`host/link`、`host/ioctrl`、`host/desktop/protocol.py`（旧 `host/gui` 复用同一实现）与 `docs/protocol.md`。

## 常见陷阱

- akeman 旧代码油门 `level` 二次缩放；新模式层只缩放一次。
- 旧 L298N 代码把 `-1` 当哨兵忽略；TB6612 驱动经 `Normalize` 处理，`-1` 输出反向 1%，勿恢复哨兵逻辑。旧 `L298N` 实现已归档到 `archive/sensor/motor/l298n.go`。
- TB6612 真值表：IN1=1/IN2=0 → 正转；0/1 → 反转；0/0 → 滑行；1/1 → 短路刹车。STBY 必须为高；默认按硬件拉高处理（`HasSTBY=false`），接 GPIO 时忘配 STBY 会导致电机不转。
- TB6612 PWM 默认 20kHz（`MotorPeriodNs=50_000`）；不要恢复旧 L298N 的 100Hz，否则会有可闻啸叫且电流纹波更大。
- PS2 读取约 3ms，勿在中断或 I2C 事务中调用。
- OLED 每帧 `0x40 + 1024` 字节；`Flush()` 非阻塞（DMA1_Channel6/I2C1_TX），启动后立即返回；上一帧 DMA 未完成时新帧被丢弃，`Wait()` 才等待收尾，DMA 不可用/关闭时回退阻塞 I2C（400kHz 约 23ms）。不要在主控制路径调用 `Wait()`。
- 超声 `sonar.Sensor.Read()` 返回 `Reading{DistanceMM, Valid}`；`Valid=false` 表示没有新回波（不是 0mm），超过 150ms 无新样本距离无效。
- 舵机脉宽：超声波 0.5–2.5ms，前轮 1.166–1.833ms，不可混用。
- Link 模式下 `ready=true` 时，500ms 无 `SetDrive`/`SetWheel` 续期超时回 Manual；Stop/SELECT 后 `ready=false` 会保持 Link，重新使能后的下一控制周期再判定。`host/desktop` 必须显式“启用 UART 驾驶”（`SetMode(3)`+`SetReady(1)`），之后每 150ms 仅发 `SetDrive`/`SetWheel` 保活；收到 `ResultNotReady`、遥测离开 Link、断线或急停时停止保活并发 `Chassis.Stop`，避免覆盖 PS2 优先权。旧 `host/gui`（legacy）在速度 0→非 0 或 PS2 接管后再次调速时发一次 `SetMode(3)`，之后每 200ms 只发 `SetWheel`。
- 改协议时先更新金帧测试 `AA 55 01 01 00 01 01 00 35 ED`，并升级 `VER`。
- 两车都依赖 DWT 节拍与失效保护；`DWT FAIL`/`DWT STALL` 时只有复位能恢复。
- 闭环默认开启：`SpeedL/SpeedR` 现在来自 50ms 速度环缓存，不要再在遥测里调用 `enc.Get()`（会吞掉速度环的脉冲）。
- 堵转会锁定并置 `ready=false`；需要先停车/重新使能。第一次调闭环先 `closedloop 0` 标定方向和 `maxpulses`。
- 关闭条件与未验证项以 `docs/known-limitations.md` 为准，不得把“待实车”写成“通过”。

## 验证与诚实

- 没有实车结果，只能写“编译/单测通过”，不能写“实车验证通过”。
- 所有未通过项写入 `docs/verification.md`，不要隐藏。
- 若发现设计规格与实现冲突，先更新规格，再改代码。

## 参考

- 需求：`docs/requirements.md`
- 实现：`docs/implementation.md`
- 协议：`docs/protocol.md`
- 硬件：`docs/hardware.md`
- 验证：`docs/verification.md`
- 已知限制：`docs/known-limitations.md`
- 技能：`.claude/skills/stm32-tinygo-car/SKILL.md`
