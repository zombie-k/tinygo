# 验证记录

- 日期：2026-11-22（2026-11-23 补充驱动层重写、TB6612 与 OLED DMA）
- 适用固件：`app/stm32/akeman`、`app/stm32/arcade`
- 当前口径：**驱动层重写（`drivers/*`、TB6612FNG、OLED DMA）已完成（2026-11-23）。格式、73 项单元测试（drivers 17 + 原有 56）、上位机构建、Python 语法检查、两车编译与尺寸均通过；实车清单（HW-01..HW-21）状态为“未执行/待实车”，本文不声称已通过硬件验收。** 未完成事项以 `docs/known-limitations.md` 为准。

---

## 1. 构建命令与尺寸记录

### 1.1 构建命令

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
```

约束（来自 `docs/requirements.md` NFR-001/NFR-002）：

- akeman Flash ≤ 63,000 字节；
- arcade Flash ≤ 62,000 字节；
- 两车 RAM ≤ 12,288 字节。

### 1.2 尺寸总表（基线 → 最终）

| 阶段 | 日期 | 固件 | code | data | bss | Flash | RAM |
|---|---|---|---:|---:|---:|---:|---:|
| 重构前基线 `ab1ee67` | 2026-11-22 | akeman | 56,580 | 6,224 | 2,632 | 62,804 | 8,856 |
| 重构前基线 `ab1ee67` | 2026-11-22 | arcade | 51,796 | 6,204 | 2,584 | 58,000 | 8,788 |
| Task 9 初版（历史） | 2026-11-22 | arcade | 52,372 | 6,196 | 2,568 | 58,568 | 8,764 |
| Task 9 修复（历史） | 2026-11-22 | arcade | 52,820 | 6,196 | 2,568 | 59,016 | 8,764 |
| Task 10（历史） | 2026-11-22 | akeman | 32,420 | 4,504 | 2,528 | 36,924 | 7,032 |
| Task 14 复测（历史） | 2026-11-22 | akeman | 32,420 | 4,504 | 2,528 | 36,924 | 7,032 |
| Task 14 复测（历史） | 2026-11-22 | arcade | 52,820 | 6,196 | 2,568 | 59,016 | 8,764 |
| Task 16 交付前复测（历史） | 2026-11-22 | akeman | 32,420 | 4,504 | 2,528 | 36,924 | 7,032 |
| Task 16 交付前复测（历史） | 2026-11-22 | arcade | 52,820 | 6,196 | 2,568 | 59,016 | 8,764 |
| Final fix wave（历史） | 2026-11-22 | akeman | 32,852 | 4,504 | 2,528 | 37,356 | 7,032 |
| Final fix wave（历史） | 2026-11-22 | arcade | 52,916 | 6,196 | 2,568 | 59,112 | 8,764 |
| 闭环 + arcade DWT + 归档（历史） | 2026-11-22 | akeman | 34,916 | 4,504 | 2,528 | 39,420 | 7,032 |
| 闭环 + arcade DWT + 归档（历史） | 2026-11-22 | arcade | 29,596 | 4,496 | 2,528 | 34,092 | 7,024 |
| **驱动层重写 TB6612 + OLED DMA（最终，实测）** | 2026-11-23 | akeman | 39,092 | 4,488 | 2,512 | **43,580** | **7,000** |
| **驱动层重写 TB6612 + OLED DMA（最终，实测）** | 2026-11-23 | arcade | 32,732 | 4,480 | 2,512 | **37,212** | **6,992** |

> 表中最后两行为当前最终交付值，具权威性；其余行为历史快照，仅用于对比。

余量（当前最终）：

| 固件 | Flash 余量 | RAM 余量 |
|---|---:|---:|
| akeman | 63,000 − 43,580 = 19,420 字节 | 12,288 − 7,000 = 5,288 字节 |
| arcade | 62,000 − 37,212 = 24,788 字节 | 12,288 − 6,992 = 5,296 字节 |

> 驱动层重写相对上一版（39,420 / 34,092）增加 akeman +4,160、arcade +3,120 Flash：TB6612、DMA 刷屏与接口 itab 有固定开销；新增功能仍必须先测尺寸。

### 1.3 阶段记录

> 以下为各历史阶段的构建记录，其中的尺寸仅代表当时快照；当前最终值以 1.2 表最后两行（闭环 + arcade DWT + 归档）为准。

#### 基线（2026-11-22，重构前）

```text
akeman  code 56580  data 6224  bss 2632 | flash 62804  ram 8856
arcade  code 51796  data 6204  bss 2584 | flash 58000  ram 8788
```

#### Task 9：arcade 入口重构（2026-11-22）

```text
   code    data     bss |   flash     ram
  52372    6196    2568 |   58568    8764
```

Flash 58,568 / 65,536，满足 arcade ≤ 62,000。

#### Task 9 修复：评审问题（2026-11-22）

修复舵机通道校验、声呐距离过期、Link 停止清理、PID Reset 与 SetTelemetry。

```text
   code    data     bss |   flash     ram
  52820    6196    2568 |   59016    8764
```

Flash 59,016 / 65,536（较修复前 +448），RAM 8,764 / 20,480。

#### Task 10：akeman 入口重构（2026-11-22）

新增 `app/stm32/akeman/config.go` 与 `main.go`，删除旧入口 `car.go`、`car.go.bak`、`car.go.bak2`。

| 构建 | Flash | RAM | 说明 |
|---|---:|---:|---|
| brief 原样（`time.NewTicker`，8 行 OLED） | 63,752 | — | 评审复测；超出 63,000 约束 |
| DWT 10ms 节拍（Task 10 初版，评审前） | 35,052 | 7,032 | 满足约束 |
| DWT 节拍 + 实时截止 + DWT 失效保护（Task 10 历史） | 36,924 | 7,032 | Task 10 复测；≤ 63,000 |
| arcade 复验 | 59,016 | 8,764 | 独立编译；≤ 62,000 |

> Task 10 初版报告中的 65,144 / 63,352 / 63,864 行属于不可复现的中间尝试，已废弃；以上表实测为准。

```text
akeman  code 32420  data 4504  bss 2528 | flash 36924  ram 7032
arcade  code 52820  data 6196  bss 2568 | flash 59016  ram 8764
```

根因：`time.NewTicker` 会连带链接 `time.Now → Local → tzdata` 及 `reflectlite`/`sync`/`hashmap` 等依赖，约 28KB Flash。akeman 主循环改由 `pkg/dwt` 周期计数器驱动 10ms 节拍（1ms 轮询），其余节拍（50/20/100/250ms）不变；DWT 不可用或计数停摆时进入最小失效保护循环。

#### Task 14：文档交付复测（2026-11-22）

用同一命令重新构建两车，尺寸与任务记录一致：

```bash
tinygo build -target=bluepill -size short -o /tmp/task14_akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/task14_arcade.elf ./app/stm32/arcade
```

```text
akeman  code 32420  data 4504  bss 2528 | flash 36924  ram 7032
arcade  code 52820  data 6196  bss 2568 | flash 59016  ram 8764
```

#### Task 16：交付前最终复测（2026-11-22）

删除死文件 `pkg/dwt/dwt.go`（除包声明外全部为注释，实现保留在 `dwt_fix_coldstart.go`），并补 `.gitignore`（`ioctrl`、`__pycache__/`、`*.pyc`）。用最终命令重新构建：

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman_final.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade_final.elf ./app/stm32/arcade
```

```text
akeman  code 32420  data 4504  bss 2528 | flash 36924  ram 7032
arcade  code 52820  data 6196  bss 2568 | flash 59016  ram 8764
```

与 Task 10/14 一致；删除注释文件不影响尺寸。两车均满足 Flash ≤63,000/≤62,000、RAM ≤12,288 约束。

#### Final fix wave：评审收尾（2026-11-22）

修复最终评审发现：GUI 保活不再每 200ms 重发 `SetMode(3)`（保留 PS2 优先权）；新增 `DriveAllowed`/`LinkExpired` 纯逻辑安全门并在两车 `control()` 入口使用；PS2 失联清零摇杆缓存；`PulseToTick` 归一化反转的舵机 Min/Max；`pid.Compute` 使用 int64 中间量并饱和；Auto 下 `ResetYaw` 复位避障；文档同步。

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman_finalfix.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade_finalfix.elf ./app/stm32/arcade
```

```text
akeman  code 32852  data 4504  bss 2528 | flash 37356  ram 7032
arcade  code 52916  data 6196  bss 2568 | flash 59112  ram 8764
```

较 Task 16：akeman +432 Flash、RAM 不变；arcade +96 Flash、RAM 不变。两车仍满足 Flash ≤63,000/≤62,000、RAM ≤12,288 约束。

#### 闭环 + arcade DWT + 归档（2026-11-22，历史）

新增 `pkg/car/speed.go` 编码器闭环（`SpeedConfig`/`SpeedController`，默认开启，50ms 速度环）；arcade 主节拍由 `time.NewTicker` 改为 `pkg/dwt.NewTicker` 并加入 DWT 失效保护；未使用代码整体移入 `archive/`（独立 `archive/go.mod`）。

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman_loop.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade_loop.elf ./app/stm32/arcade
```

```text
akeman  code 34916  data 4504  bss 2528 | flash 39420  ram 7032
arcade  code 29596  data 4496  bss 2528 | flash 34092  ram 7024
```

较 final fix wave：akeman +2,064 Flash（速度环代码）；arcade −25,020 Flash（移除 `time.NewTicker` 依赖链）、RAM −1,740。两车均满足 Flash ≤63,000/≤62,000、RAM ≤12,288 约束。

#### 驱动层重写：TB6612 + OLED DMA（2026-11-23，当前最终）

新增根目录 `drivers/{motor,tracking,sonar,imu,gamepad,oled}`：接口 + 纯逻辑 + `//go:build tinygo` 硬件实现；电机由 L298N（100Hz）改为 TB6612FNG（默认 20kHz，STBY 可选 GPIO）；OLED 改为 1024 字节显存双缓冲 + DMA1_Channel6/I2C1_TX 非阻塞刷新，DMA 不可用回退阻塞 I2C；旧 `sensor/*`、`pkg/remote`、`pkg/display` 驱动归档到 `archive/`。

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman_drivers.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade_drivers.elf ./app/stm32/arcade
```

```text
akeman  code 39092  data 4488  bss 2512 | flash 43580  ram 7000
arcade  code 32732  data 4480  bss 2512 | flash 37212  ram 6992
```

较闭环版：akeman +4,160 Flash、−32 RAM；arcade +3,120 Flash、−32 RAM。两车均满足 Flash ≤63,000/≤62,000、RAM ≤12,288 约束。TB6612 STBY、20kHz 波形与 OLED DMA 稳定性均**未实车验证**，见 HW-18..HW-20。

---

## 2. 测试命令与单元测试

### 2.1 命令

```bash
# 格式检查（含驱动层；无输出即通过）
# 旧 sensor/* 已归档，不再纳入格式检查范围
gofmt -l drivers pkg/car pkg/protocol pkg/pid pkg/tool app/stm32 host/link host/ioctrl

# 纯逻辑测试（不需要硬件；含驱动层纯逻辑）
go test ./drivers/... ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link

# 详细输出（2026-11-23 驱动层重写后实际执行，73 项全部 PASS）
go test -count=1 -v ./drivers/... ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link

# 上位机构建（-o 才会生成可执行文件）
go build -o /tmp/ioctrl-check ./host/ioctrl

# Python 语法检查（避免在工作树生成 __pycache__）
PYTHONPYCACHEPREFIX=/tmp/pycache python3 -m py_compile host/desktop/*.py host/gui/*.py  # host/gui 为 legacy

# 桌面协议自检（无需显示器/硬件；依赖 pyserial/matplotlib 仅用于 GUI，自检本身不导入 Tk）
python3 host/desktop/main.py --self-test

# 串口列表（无 pyserial 时回退 glob，不会崩溃）
python3 host/desktop/main.py --list-ports

# 如需启动 GUI（本验证环境无显示器，未执行）：
# python3 -m pip install -r host/desktop/requirements.txt
# python3 host/desktop/main.py
```

### 2.2 测试清单

`drivers/*`（17 项，纯逻辑，不编译 `//go:build tinygo` 硬件文件）：

| 包 | 测试 | 覆盖点 |
|---|---|---|
| `drivers/motor`（2） | `TestNormalize` | -100..100 拆分方向/幅值，越界夹紧，`-1` → 反向 1 |
| | `TestDuty` | 幅值 × Top / 100，0/越界/top=0 边界 |
| `drivers/tracking`（2） | `TestCompute` | 5 路权重 +200/+100/0/-100/-200、均值、掩码、全白 |
| | `TestPinState` | OLED 五路电平字符串 |
| `drivers/sonar`（3） | `TestPulseNanosToMM` | 1ms→171mm、2ms→343mm、23ms→3944mm、0/负值 |
| | `TestMedian3` | 三样本中位数与噪声抑制 |
| | `TestValidMM` | >0 且 ≤4000mm；0/负值/4001 无效 |
| `drivers/imu`（4） | `TestYawIntegrator` | 1°/s×1s=100 centideg；符号反转 |
| | `TestYawDeadzone` | 死区内输出 0 |
| | `TestYawDtCap` | dt 超 MaxDtMs 截断 |
| | `TestYawReset` | Reset 清零 |
| `drivers/gamepad`（4） | `TestDecode` | 9 字节读包、按键位、摇杆归一化 |
| | `TestDecodeInvalid` | 短包/ID 高半字节非 0x7 拒绝 |
| | `TestStickPercent` | 死区 118..138、端点 -90/89、中点 |
| | `TestPressed` | 上升沿检测，按住不重复触发 |
| `drivers/oled`（2） | `TestLineY` | 行基线 7/15/…/63 与越界夹紧 |
| | `TestFit` | 按字符数裁剪，短串/0 列 |

`pkg/car`（31 项）：

| 文件 | 测试 | 覆盖点 |
|---|---|---|
| `motion_test.go` | `TestClamp100` | -100..100 限幅 |
| | `TestArcadeMix` | 差速混控与限幅 |
| | `TestAckermannMix` | 阿克曼内侧轮降速 |
| | `TestWheelToArcade` | 左右轮反解油门/转向 |
| | `TestNormalizeMotorSpeed` | -1 不再被哨兵忽略 |
| | `TestServoPulse` | 转向/角度脉宽端点与夹紧 |
| | `TestServoPulseReversed` | 反转 Min/Max 后转向/角度端点与中心 |
| | `TestPulseToTick` | 500/1500/2500µs → 102/307/512 tick |
| | `TestPulseToTickReversed` | 反转范围两端各自映射，不被夹到同一端 |
| `control_test.go` | `TestTrackerTurn` | PID 方向与 `level×2` 限幅 |
| | `TestYawTurn` | 偏航比例转向 |
| | `TestYawReached` | 5° 容差、左右方向 |
| | `TestDriveAllowed` | ready/Link/Manual/Tracker/Auto 与 PS2 失联安全门 |
| | `TestLinkExpired` | 零值/未超时/恰好/超过 500ms 边界 |
| `mode_test.go` | `TestManualOutput` | level 单次缩放、红外限速、倒车不限 |
| | `TestTrackerOutput` | 循迹油门=level、转向 |
| | `TestLinkOutput` | Link 下发值限幅 |
| `avoid_test.go` | `TestChooseDirection` | 45° 优先、90°、180°、红外融合 |
| | `TestAvoidIdleAndTrigger` | Idle 直行与触发 |
| | `TestAvoidScanAndArcTurn` | 扫描→弧线→停车→冷却→Idle |
| | `TestAvoidTurnTimeoutWithoutIMU` | 无 IMU 时间兜底 |
| | `TestAvoidMeasureTimeout` | 测量超时按 999mm 继续 |
| | `TestAvoidTankMode` | Tank 模式输出交给 app |
| | `TestAvoidReset` | Reset 回 Idle |
| `speed_test.go` | `TestSpeedOpenLoopAndDeadzone` | 开环输出与 `MinPWM` 死区补偿 |
| | `TestSpeedTargetMappingAndSlew` | 目标×MaxPulses/100 映射、每周期斜率限制 |
| | `TestSpeedPIDConverges` | 增量 PID 使实际脉冲收敛到设定值 |
| | `TestSpeedDirectionSign` | `EncoderSign` 方向修正 |
| | `TestSpeedStallLockAndReset` | 连续无脉冲锁定、目标 0/Reset 清除 |
| | `TestSpeedSetPIDAndMaxPulses` | 在线设置 PID/满速脉冲并复位状态 |
| | `TestSpeedDisableClearsLock` | 关闭闭环清除锁定并走开环 |

`pkg/pid`（3 项）：

| 测试 | 覆盖点 |
|---|---|
| `TestComputeBasic` | 放大 1000 倍的基本输出 |
| `TestComputeSaturatesPositiveOverflow` | Ki×积分超出 int32 时饱和到 `MaxInt32` |
| `TestComputeSaturatesNegativeOverflow` | 负向溢出饱和到 `MinInt32` |

`pkg/protocol`（17 项）：

| 测试 | 覆盖点 |
|---|---|
| `TestCRC8Known` | ping CRC = 0x35 |
| `TestCRC8StandardVector` | `"123456789"` → 0xF4 |
| `TestEncodePingGoldenFrame` | 金帧 `AA 55 01 01 00 01 01 00 35 ED` |
| `TestParserRoundTrip` | 编解码一致性 |
| `TestParserResync` | 噪声后重同步 |
| `TestParserBadCRC` | 坏 CRC 帧被拒绝 |
| `TestParserBadTail` | 坏尾字节被拒绝 |
| `TestEncodeSmallBuffer` | dst 过小返回 0 |
| `TestTelemetryRoundTrip` | 16B 遥测编解码 |
| `TestParseTelemetryShort` | 短遥测被拒绝 |
| `TestTelemetryGoldenFrame` | 遥测金帧（26 字节） |
| `TestParserRejectsOversizeLenAndResyncs` | LEN>32 丢帧并重同步 |
| `TestMaxPayloadRoundTrip` | 32B 载荷、42B 最大帧 |
| `TestEncodeRejectsOversizePacketLen` | LEN=33 拒绝编码 |
| `TestNewPacketTruncatesOversizePayload` | 超长载荷截断 |
| `TestParserRecoversAfterBadCRC` | 坏帧后紧跟好帧可恢复 |
| `TestBackToBackFrames` | 连续两帧全部解析 |

`pkg/tool`（2 项）：`TestItoa`（负数）、`TestBoolStr`。

`host/link`（3 项）：`TestFeedKeepsAllFrames`（一次读取多帧不丢）、`TestFeedHandlesSplitFrame`（跨块帧）、`TestReadOneDrainsPending`（先取队列）。

> 旧 `sensor/mpu6050` 的 `TestQuatScale` 已随驱动归档，不再运行。

### 2.3 当前结果

2026-11-23（驱动层重写后）执行 `go test -count=1 -v ./drivers/... ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link`：**全部 PASS**（73 项：drivers 17、pkg/car 31、pkg/protocol 17、pkg/pid 3、pkg/tool 2、host/link 3）。`gofmt -l drivers pkg/car pkg/protocol pkg/pid pkg/tool app/stm32 host/link host/ioctrl` 无输出；Python `py_compile` 通过；`archive/` 为独立模块，不参与上述测试与构建。这仅证明纯逻辑与编解码正确，不覆盖硬件与实时行为（TB6612 STBY、20kHz 波形、OLED DMA 均未实车验证）。

2026-11-22（桌面上位机实现后）：`python3 -m py_compile host/desktop/*.py host/gui/*.py`（`host/gui` 为 legacy，仅语法检查）通过；`python3 host/desktop/main.py --self-test` **PASS**（CRC、金帧、分片、坏帧重同步、遥测往返）；`--list-ports` 在 pyserial 缺失时回退 glob 可用。安装 pyserial 后使用 PTY 假设备验证了 TX/RX 帧与遥测解析。当前环境无显示器，**GUI 未启动**；界面交互未验证，待按 3.3 手动检查。

---

## 3. 实车验证清单（21 项模板）

> **状态：未执行/待实车（2026-11-23 驱动层重写后确认）。** 本表为**待执行模板**，当前“结果”均为“待验证”。执行时填写实际结果、记录人和日期，并在第 4 节记录未通过项。HW-13..HW-21 与 `docs/known-limitations.md` 第 2 节一致。

| 编号 | 项目 | 步骤 | 预期 | 结果 | 记录人/日期 |
|---:|---|---|---|---|---|
| HW-01 | 上电与自检（AC-003） | 两车分别上电；观察 OLED、UART、LED；拔掉 PS2 接收器再上电 | 1s 后初始化；OLED 出现 `System Init...`；akeman 串口出现 MPU 校准提示；无 PS2 时 OLED 显示 `No PS2`；LED 指示符合定义 | 待验证 | |
| HW-02 | 手动模式与 level（AC-004） | 按 START 使能；推右摇杆 Y、拨左摇杆 X；三角/叉调 level；R1/R2 清零；akeman 遮挡红外 | 前进/后退/左右方向正确；level 只缩放一次（同 level 车速明显高于旧版）；红外触发时前进油门 ≤30、倒车不受限 | 待验证 | |
| HW-03 | 安全联锁与急停（AC-010） | 不按 START 推摇杆；SELECT；发 `SetMode(9)`；发越界舵机通道 | 车轮不转；SELECT 立即停；`SetMode(9)` 返回 `ResultBadArg` 且模式保持原值（内部 default 回退分支协议不可达，需注入/单测覆盖）；越界返回错误码且舵机不动 | 待验证 | |
| HW-04 | 循迹模式（AC-005） | 按 L2；直道、左右弯、全白丢线；切模式后重新压线 | 不脱线；转向方向正确；转向限幅有效；全白直行；切模式无积分残留 | 待验证 | |
| HW-05 | 自动避障触发与扫描（AC-006） | 按 Square 进入 Auto；正前方放 30cm 纸板；观察云台顺序 | 进入避障；扫描顺序左 90/左 45/右 45/右 90；单方向约 450ms 内完成 | 待验证 | |
| HW-06 | 避障选向与结束（AC-006） | 分别遮挡左/右/正前/三面；观察转向 | 单侧遮挡不向该侧转；45° 优先；三面围堵 180° 调头；到角或超时后停车 300ms、直行 300ms 回 Idle | 待验证 | |
| HW-07 | Link 模式与超时（AC-007） | `./ioctrl -p <port> mode 3`；循环发 `drive/wheel`；停止发送；按 L1；再用 `host/desktop` 显式“启用 UART 驾驶”后按 PS2 L1 | 远程可控；停止 0.5s 后停车、mode 回 0、ready=0；L1 立即回 Manual；`host/desktop` 的 150ms 保活收到 `ResultNotReady` 或遥测离开 Link 后停止发送并退出 UART 驾驶，不再用 `SetMode(3)` 把模式拉回 Link；断开串口后无残留保活帧 | 待验证 | |
| HW-08 | 协议端到端与鲁棒性（AC-008） | 分别执行 `./ioctrl -p <port> ping`、`status`、`sonar`、`tracker`、`yaw`、`speedpid 500 800 0`、`closedloop 1`、`maxpulses 370 370`；用 Python 注入坏 CRC/坏尾字节/超长 LEN 帧（见 3.1）后再发正常命令 | 请求/响应/遥测互通；闭环命令返回 OK；负 PID/0 脉冲返回 BadArg；坏帧被丢弃；后续好帧仍可解析 | 待验证 | |
| HW-09 | 遥测与 OLED 一致性（AC-009） | `monitor` 同时观察 OLED 4 分钟 | 默认 100ms 周期；字段一致；无回波时距离 0xFFFF；标志位与状态一致 | 待验证 | |
| HW-10 | PS2 失联与 DWT 保护（AC-010） | Manual/Tracker/Auto 中拔掉接收器；拔掉后再发 `SetReady(1)` 与 `SetDrive`；两车分别人为制造 DWT 停摆后复位 | 非 Link 模式立即停车；PS2 失联后即使 `SetReady(1)`（遥测 `FlagReady=1`）也不得运动（`DriveAllowed`：Manual 必须连接 PS2；Tracker/Auto 在 `StopOnLinkLoss=true` 时必须连接）；Link 由 500ms 超时停；两车进入失效保护后仅 Ping/Status/System.Stop/Chassis.Stop/SetTelemetry 可用；复位恢复 | 待验证 | |
| HW-11 | OLED 显示（AC-011） | 两车各运行 4 分钟观察 | 250ms 刷新；akeman 8 行、arcade 7 行；负值正常显示；无明显闪烁 | 待验证 | |
| HW-12 | 10 分钟长跑与配置记录（AC-012） | 连续运行 10 分钟；检查复位、I2C 死锁、PS2 掉线；记录任何参数变更（含 `speedpid`/`closedloop`/`maxpulses`） | 无异常复位；控制可用；配置变更与验证结果写入本文件 | 待验证 | |
| HW-13 | 闭环方向（AC-015） | 架起车轮；`./ioctrl closedloop 0`、`mode 3`、`ready 1`、`wheel 100 100`；读 `SpeedL/SpeedR` | 两轮同向；前进时两侧速度为正；若反，调整电机线或 `EncoderSign` | 待验证 | |
| HW-14 | 闭环满速脉冲标定（AC-015） | 开环 100% 跑稳定；记录每个 50ms 周期脉冲数；`./ioctrl maxpulses <left> <right>` | 左右脉冲随转速线性；写入后遥测与设定一致；参数记录 | 待验证 | |
| HW-15 | 闭环低速/高速与 PID（AC-015） | 闭环 20%/50%/80% 各 10s；`./ioctrl speedpid <kp> <ki> <kd>` 调整 | 速度稳定、无明显振荡；20% 不死区卡住；参数记录 | 待验证 | |
| HW-16 | 堵转保护（AC-015/AC-016） | 车轮顶住障碍，闭环给 50% 目标；观察 `ready` 与 PWM；`closedloop 1`/重设参数/重新使能后恢复 | 连续无脉冲约 1s 后停机、`ready=false`；清除锁定后可控；不冒烟/不堵转发热 | 待验证 | |
| HW-17 | 归档隔离（AC-016） | 根目录执行 `go test ./pkg/...`、`go test ./drivers/...`、`go build ./app/...`；访问 `archive/` | 不进入 `archive/`；两车构建不受影响；`archive/go.mod` 隔离生效；活跃代码不导入 `sensor/*`、`pkg/remote`、`pkg/display` | 编译已验证；实车/构建待复核 |
| HW-18 | TB6612 STBY（AC-018） | 默认配置（`HasSTBY=false`，模块 STBY 上拉）上电使能；再把 STBY 接 GPIO 并置 `HasSTBY=true`，拉低/拉高 | 默认配置电机可转；拉低 STBY 立即停转，拉高恢复；不会出现“代码运行但电机不转” | 待验证 |
| HW-19 | TB6612 20kHz/刹车/滑行（AC-018） | 示波器测 PB8/PB9；分别调用 `Stop()`、`Brake()`、正转/反转 | PWM 周期约 50µs（20kHz）；Stop 四路方向低+PWM 0；Brake 四路方向高+PWM 0；正反转符合真值表；无异常发热 | 待验证 |
| HW-20 | OLED DMA vs 阻塞（AC-011/AC-018） | 250ms 刷新运行 10 分钟；`SetDMA(false)` 对比；观察花屏/NACK/掉帧 | DMA 模式下刷新稳定、主循环不被 23ms 阻塞；忙时丢帧不撕裂；阻塞回退可正常显示；无 I2C 死锁 | 待验证 |
| HW-21 | 驱动层接口与回归（AC-017） | 检查两车以 `drivers/*` 接口持有设备；运行 `go test ./drivers/...`；两车构建 | 73 项 PASS；两车尺寸 43,580/37,212；旧驱动无引用；接口替换不影响控制逻辑 | 编译/单测已验证；实车待复核 | |

### 3.1 坏帧注入（HW-08）

`host/ioctrl` 只生成合法帧，坏 CRC/坏尾字节/超长 LEN 需用 Python（`host/desktop/protocol.py`）+ `pyserial` 构造并直接写串口：

```python
import sys, serial
sys.path.insert(0, "host/desktop")
import protocol

frame = bytearray(protocol.encode_request(0x00, 0x01, 7))  # System.Ping, seq=7
frame[-2] ^= 0xFF        # 坏 CRC
# frame[-1] = 0x00       # 坏尾字节
# frame[7] = 33          # 超长 LEN（> MaxPayload）
serial.Serial("/dev/ttyUSB0", 115200, timeout=0.5).write(frame)
```

发送坏帧后立即执行 `./ioctrl -p <port> ping`，确认固件丢弃坏帧后仍能解析好帧并响应。

### 3.2 执行约定

1. 首次上电架空车轮，确认方向与限位后再落地；先确认 TB6612 STBY 为高（模块上拉或 `HasSTBY=true`）。
2. 每项测试前确认电池电量与共地；测试后断电检查接线。
3. 失败项登记到第 4 节，不得删除或跳过。
4. 任何 `config.go` 默认值变更必须记录日期、旧值/新值、验证结果。

### 3.3 上位机 GUI 手动检查（`host/desktop`，待执行）

> 当前验证环境无显示器，**GUI 未启动**。自动化部分仅覆盖 `py_compile`、`--self-test`、`--list-ports` 以及 PTY 假设备的 TX/RX/遥测解析；下表全部待手动执行。

| 编号 | 项目 | 步骤 | 预期 | 结果 |
|---:|---|---|---|---|
| GUI-01 | 连接与端口 | 启动 `python3 host/desktop/main.py`；刷新并选择串口；连接/断开 | 端口列表正确；115200；状态与 TX/RX/ERR 正常更新；断开无异常 |
| GUI-02 | 遥测 | 连接后观察状态页与监视页 | 约 10 帧/秒；模式/Ready/Link/距离/轮速/偏航与 OLED 一致；距离无效显示合理 |
| GUI-03 | UART Link 驾驶 | 点击“启用 UART 驾驶”；给油门/转向；停车；断线或关闭 Link | 车辆受控；每 150ms 续期；停止约 500ms 后停车并退出 Link；断线无残留运动 |
| GUI-04 | PS2 接管 | UART 驾驶中按 PS2 L1/L2/Square | PS2 立即接管；GUI 收到 `ResultNotReady` 或遥测离开 Link 后停止续期，不再抢回控制 |
| GUI-05 | 急停 | 驾驶中按空格或红色急停 | 立即发送 `Chassis.Stop`；界面清空驾驶输入；车辆停车 |
| GUI-06 | 调参 | 设置循迹/速度 PID、闭环开关、最大脉冲、遥测周期；Ping/Status/Reset/ResetYaw | 均返回成功码；监视页可见结果；掉电后恢复固件 `config.go` 默认值 |
| GUI-07 | 舵机/传感器 | 设置转向角度/脉宽/回中、超声波云台角度；读取距离/循迹/偏航 | 舵机动作正确；读数与遥测/OLED 一致 |
| GUI-08 | 日志与 CSV | 保存日志；开启 CSV 遥测记录 | 日志含 TX/RX 帧与结果码；CSV 可按时间追加且无损坏 |
| GUI-09 | 曲线 | 观察速度 L/R、距离、偏航曲线；暂停/清空 | 滚动 60s；倒车负速度可见；清空后正常重绘 |

手动检查通过后在本表填写日期、车型与结果；失败项按第 4 节模板登记，不得删除或跳过。

---

## 4. 未通过项记录模板

复制以下模板为每个失败项建档：

```text
### 失败项 <编号>：<一句话标题>

- 日期：
- 固件/提交：
- 车型：akeman / arcade
- 关联需求/验收：<FR/AC 编号>
- 环境：电池电压、场地、地面、负载、蓝牙/串口方式

**现象**
<实际观察到的行为，附 OLED/串口输出、遥测字段、视频/照片路径>

**复现步骤**
1. ...
2. ...
3. ...

**怀疑原因**
- [ ] 参数（PID/阈值/舵机范围/level）
- [ ] 接线/供电/共地
- [ ] 传感器/执行器故障
- [ ] 固件逻辑/时序
- [ ] 协议/上位机
- [ ] 其他：

**下一步**
<最小复现实验、需采集的数据、责任人/期限>

**处理结果**
<修复提交、参数变更、验证日期与结论；未解决则写明当前规避方案>
```

---

## 5. 已知限制

以下限制来自当前最终代码；**权威清单与逐项状态以 `docs/known-limitations.md` 为准**（另见 `docs/requirements.md` 第 12 节、`docs/analysis.md` 第 7 节）。在实车验证前不应视为缺陷：

1. **无独立看门狗**：主循环若被 I2C/PS2 长时间阻塞，PWM 会保持最后值；两车仅有 DWT 停摆检测与最小失效保护循环，未启用 IWDG。
2. **MPU 缺失不可检测**：`mpu6050.New` 总是返回非 nil，`HasIMU` 实际恒为 true；无 IMU 时可能按错误偏航结束转向。可临时 `UseYaw=false` 走时间兜底。
3. **偏航积分漂移**：长时间运行偏航会漂移；需要时 `ResetYaw` 或重新上电校准。
4. **Cooldown 盲行**：避障转向后 300ms Cooldown 内不重新检测障碍。
5. **OLED 行宽**：极端数值可能超过约 21 个半角字符，被 SSD1306 裁剪。
6. **PS2 边沿检测**：50ms 轮询 + 边沿检测，极短点按可能漏检。
7. **配置不持久**：参数（含 `speedpid`/`maxpulses`/`closedloop`）只存在 RAM，复位后恢复 `config.go` 默认值。
8. **协议无重传/认证**：8 位 SEQ 回绕；UART 命令队列（容量 4）满时丢弃新包。
9. **EVT 未发送**：`Obstacle/ModeChanged/Error` 事件已定义但未实现，主机只能轮询/看遥测。
10. **循迹丢线直行**：全白时按 level 直行，未实现“丢线停车”。
11. **闭环参数未标定**：`MaxPulsesL/R=370`、`speedpid=500/800/0` 仅为估算；未完成 HW-13..HW-16 前不得声称速度稳定。闭环默认开启，首次烧录必须架空车轮或先 `closedloop 0`。
12. **闭环无物理量换算**：`SpeedL/SpeedR` 是每 50ms 脉冲数，不是 mm/s；轮径/减速比变化后需重新标定。低速每周期脉冲少，可能存在轻微顿挫。
13. **归档代码不保证可编译**：`archive/` 仅作历史参考（独立 `archive/go.mod`）；旧驱动已全部移入 `archive/`（`archive/sensor/motor/l298n.go`、`archive/sensor/tracking/track.go`、`archive/sensor/ultrasonic/hcsr04.go`、`archive/sensor/mpu6050/*`、`archive/pkg/remote/playstation.go`、`archive/pkg/display/oled.go`），活跃包只保留入口实际使用的文件，且不再导入 `sensor/*`、`pkg/remote`、`pkg/display`。
14. **旧上位机不兼容**：`host/pi4b`、`host/gamepad` 已归档到 `archive/host/`，仍使用旧 `pkg/ioctrl`（22 字节/8 字节帧）；新控制请用 `host/ioctrl` 或 `host/desktop`。`host/gui` 为 legacy 参考，复用 `host/desktop/protocol.py`；上位机 GUI 尚未在无显示器环境启动验证（见 3.3）。
15. **实车行为全部待验证**：本文所有“已通过”仅指编译与纯逻辑单元测试；HW-01..HW-21 / AC-003..AC-018 尚未执行，见第 3 节模板与 `docs/known-limitations.md`。
16. **TB6612 STBY 接线**：默认 `HasSTBY=false`，假定模块 STBY 硬件上拉；若 STBY 悬空或接 GPIO 未配置，电机不转，容易误判为驱动/代码故障。
17. **PWM 频率变化**：TB6612 默认 20kHz，旧 L298N 为 100Hz；电流纹波、可闻噪声与电机发热特性随之改变，尚未实车对比。
18. **OLED DMA 未实车验证**：DMA1_Channel6/I2C1_TX 刷屏只在编译/主机层验证；DMA 忙时新帧会被丢弃，I2C1 与其他设备共用，长线/干扰下可能 NACK/花屏；可 `SetDMA(false)` 回退阻塞 I2C。
19. **接口开销已实测**：驱动层重写后 akeman 43,580 / arcade 37,212，较上版 +4,160/+3,120 Flash；接口与 DMA 有固定成本，后续加抽象需先测尺寸。
