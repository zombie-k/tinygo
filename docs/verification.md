# 验证记录（四套 STM32 固件与全栈主机）

- 日期：2026-12-20（STM32 固件统一底座 + 编译期 DCE 裁剪重构后全量复测）
- 工具链：TinyGo 0.44.0 (LLVM 22.1.4) / Go 1.25.1 / Python 3（本机）
- 目标：STM32F103C8T6（bluepill），PCB V2，统一 4KB 栈 `targets/bluepill-4k.json`
- 依据：设计 §13.3 的 14 项实车清单 + 新能力 A1–A10；需求 [`requirements.md`](requirements.md)

> ## ⚠️ 当前状态：**not yet real-car verified / 未实车验证**
>
> 本文所有实车项（第 6 节 14 项 + A1–A10）均为**待执行占位**，没有在实车上验证过。
> 已完成的只有电脑侧编译、host 单元测试、静态检查，以及两车 TinyGo 构建
> 尺寸。控制方向、舵机端点、PS2 失联时序、避障效果、电源稳定性等结论
> **均未成立**。在实车逐项回填之前，不得对外声称“已调好/已验证”。

---

## 1. 环境与基线

| 项目 | 值 |
|------|----|
| 操作系统 | Linux（本机） |
| TinyGo | 0.44.0（LLVM 22.1.4） |
| Go | 1.25.1 |
| 目标 | `-target=./targets/bluepill-4k.json`（四车统一 4KB 主栈） |
| 模块 | `github.com/zombie-k/tinygo` |
| 生产入口 | `./firmware/app/{akeman,arcade/enc,arcade/tt,follow}` |
| 基线版本 | 2026-12-20 `gemini/tinygo_refactor-unify-firmware`（单底座 + `control.Caps` 编译期 DCE 裁剪后实测） |
| 实车 | 未连接/未验证 |

## 2. 构建与测试命令

### 2.1 四车构建 / 尺寸

```bash
./scripts/build.sh
```

预期：exit 0，编译 `/tmp/{akeman,arcade-enc,arcade-tt,follow}.elf` 并打印 `code/data/bss/flash/ram` 表。当前实测见 §3。

### 2.2 全量主机测试（Go + `-race` + 协议 schema + Python）

```bash
./scripts/test.sh
go build -o /tmp/simstep ./vision/follow/cmd/simstep
```

当前结果（2026-12-14 实测）：
- `gofmt -l firmware pkg edge host vision`：**无输出**
- 纯 Go 包（15 个含测试包，另 `simstep` 无测试文件）+ 宿主机可测驱动（7 包）：**全部 `ok`**
- 并发包 `go test -race`（10 包，含 `pkg/{protocol,relay,transport}`、`edge/agent`、`vision/{capture,detect,detect/ultraface,detect/yolo,follow,follow/bridge}`）：**全部 `ok`**
- `go build`：`edge/agent`、`host/ioctl`、`host/gamepad`、`vision/follow/cmd/simstep` 全部 exit 0
- `python3 scripts/gen-protocol.py --check`：**OK**（Go `pkg/protocol`/`pkg/relay` 与 Python `host/desktop` 匹配 `pkg/protocol/schema.json`）
- Python 语法检查 + `desktop`/`bluetooth` 自检：**SELF-TEST PASS**
- Python 单测：**38 tests OK**（`host/desktop` 23 + `host/bluetooth` 4 + `vision/sim` 11）

### 2.3 一键脚本与烧录（需要实车）

```bash
./scripts/build.sh                    # 四车构建（统一 targets/bluepill-4k.json）
./scripts/build-examples.sh           # 外设示例构建
./scripts/test.sh                     # 全量 gofmt + Go/-race + schema + Python 校验
./scripts/flash.sh ./firmware/app/akeman
./scripts/flash.sh ./firmware/app/arcade/enc
./scripts/flash.sh ./firmware/app/arcade/tt
./scripts/flash.sh ./firmware/app/follow
```

烧录前确认 SWD 可用、目标车已断电/复位；一次只接一辆车，避免串口混淆。

## 3. 资源记录（2026-12-20 实测）

预算：Flash ≤ 63,000B；RAM ≤ 12,288B（静态 data+bss + 约 2.1KB OLED 堆 + 4KB 主栈，总计 ≤ 20KB 芯片 SRAM）。

| 固件 | code | data | bss | Flash（code+data） | RAM（data+bss） | Flash 余量 | 静态 RAM 余量 | 结论 |
|------|-----:|-----:|----:|-------------------:|----------------:|-----------:|--------------:|------|
| `akeman` | 49,492 | 1,812 | 4,048 | **51,304** | **5,860** | 11,696 | 6,428 | ✅ 通过（DCE 剔除云台） |
| `arcade/enc` | 38,724 | 1,812 | 4,048 | **40,536** | **5,860** | 22,464 | 6,428 | ✅ 通过（DCE 剔除 IMU/避障/转向/云台） |
| `arcade/tt` | 47,748 | 1,812 | 4,048 | **49,560** | **5,860** | 13,440 | 6,428 | ✅ 通过（DCE 剔除编码器/转向/云台） |
| `follow` | 40,244 | 1,812 | 4,048 | **42,056** | **5,860** | 20,944 | 6,428 | ✅ 通过（DCE 剔除 IMU/循迹/转向/避障） |

说明：

- 以上为 2026-12-20 执行 `./scripts/build-cars.sh`（`targets/bluepill-4k.json`、统一 `apprun.App.Run(caps, &spec)` 编译期 `control.Caps` DCE 裁剪、2500ms IWDG、`i2cbus.EnterControl` 硬件自愈与统一 Offboard 门控）的本机 TinyGo 实测产物；经 `arm-none-eabi-nm` 核验各裁剪车型未链入未装配外设与云台代码。
- `-size short` 的 RAM 只含 data+bss；OLED `Device` 在 TinyGo 堆上（`TestDeviceSizeBudget` 锁定 ≤2100B），实际运行静态+堆约 7.9–8.0KB，加上 4KB 主栈（`App.Run` 主栈帧 976B）合计约 12.0KB，远低于 20KB SRAM 上限。
- 四车全部使用固定 `time.Sleep` 网格（`apprun.TickGrid`），不引入 `time.Ticker` 的 zoneinfo/格式化运行时；未在实车测量栈深度/中断嵌套最坏情况。

### 3.1 外设示例（仅编译，未实机）

`scripts/build-examples.sh` 的示例均通过（含 oled_demo/bluetooth/servo_ps2） `tinygo build -size short`：

| 示例 | Flash | RAM |
|------|------:|----:|
| `oled` | 12,216 | 3,552 |
| `ps2` | 15,648 | 3,596 |
| `motor` | 11,504 | 4,084 |
| `sonar` | 9,048 | 3,604 |
| `line` | （见构建输出） | （见构建输出） |
| `oled_demo` / `bluetooth` / `servo_ps2` | （见构建输出） | （见构建输出） |
| `mpu6050` | 12,968 | 3,560 |
| `servo` | 10,672 | 3,488 |
| `encoder` | 8,532 | 3,444 |

这些数字只证明示例可构建，不证明外设/接线/方向已在实车通过。

## 4. 单元测试覆盖摘要

本次实际运行（2026-12-14 `./scripts/test.sh` 电脑侧复测）：

| 包 / 套件 | 用例数 | 结果 | 主要覆盖 |
|----|---------------:|------|----------|
| `firmware/control` | 全绿 | ok | 混控/正交转向（AK/AR）/舵机脉宽；PID 符号/积分/Reset；循迹/避障/Offboard 门控；安全门/PS2 统一键位/Stop/SetMode；速度环与堵转锁存；二维云台状态机；热路径 `AllocsPerRun == 0` |
| `firmware/comm` | 全绿 | ok | 权限矩阵、Stop-wins、防本地武装劫持、SetMode/SetReady 跳变拍 Action 拒绝、实时 `st.IMUOK` 状态位、Drive/Wheel、PID/Level/速度环/HeadingPI、云台、能力检查、无分配 |
| `firmware/internal/apprun` | 3 | ok | 三点超声中值滤波 `SonarFilter`、舵机运动静音窗 `SonarMuteMs` |
| `pkg/protocol` | 33 | ok | golden 帧、CRC8、编解码往返、坏帧重同步、24B/16B 遥测、mailbox FIFO/带外急停/并发（含 `-race`） |
| `pkg/relay` | 4 | ok | UDP 14B 分片重组、多通道复用、`MEDIA_FRAME` 与中枢信令（含 `-race`） |
| `pkg/transport` | 12 | ok | 端点解析、串口/UDP 请求匹配与并发（含 `-race`） |
| `pkg/textfmt` | 3 | ok | `Itoa` / `AppendItoa` 与零分配 |
| `firmware/driver/{motor,servo,mpu6050,ps2,sonar,line,i2cbus}` | 22 | ok | 7 个宿主机可测驱动（`motor` 4、`servo` 1、`mpu6050` 6、`ps2` 6、`sonar` 1、`line` 1、`i2cbus` 3） |
| `edge/agent` | 6 | ok | 控制权白名单仲裁、急停抢占、Fail-Closed 遥测看门狗与 UDP 转发（含 `-race`） |
| `host/ioctl` | 4 | ok | CLI 命令解析与协议帧构建 |
| `vision/{capture,detect,detect/ultraface,detect/yolo,follow,follow/bridge}` | 48 | ok | 三缓冲 `FrameSlot`（4）、检测核心/YOLO/UltraFace（11）、控制律/滤波/串级云台（32）、3D 桥接（1）（均含 `-race`） |
| `host/desktop`（Python `unittest`） | 23 | ok | 协议编解码、中继 UDP、地面站引擎、Demo 仿真、自动整定 |
| `host/bluetooth`（Python `unittest`） | 4 | ok | MAC 校验、rfcomm 计划、协议路径 |
| `vision/sim`（Python `unittest`） | 11 | ok | 3D 闭环仿真核心、`simstep` 联调与声呐门控 |
| **合计** | **295 Go + 38 Python** | **全部 ok** | OLED/DWT/encoder 需 TinyGo，不在 host 表内 |

未覆盖/仅代码审查：

- 驱动层 `machine` 外设（GPIO/I2C/TIM/中断）无法在 host 执行；
- 真实 10ms 调度、I2C 400kHz 波形、PS2 电气时序、超声回波、舵机机械端点；
- 实车电源/堵转/连续 10 分钟稳定性；
- `legacy/`（含旧 `pkg/*`、`sensor/*`）不在生产路径，不要求测试，也不保证可编译。

## 5. 电脑侧结论（2026-12-14 复测）

| 检查 | 结果 | 证据/备注 |
|------|------|-----------|
| 四车 `tinygo build`（`./scripts/build.sh`） | ✅ 通过 | 统一 `targets/bluepill-4k.json`，尺寸见 §3 |
| 全量主机测试（`./scripts/test.sh`） | ✅ 通过 | 15 纯包 + 7 驱动 + 10 并发包 `-race`（295 Go `Test*`）+ 38 Python 单测 |
| 边缘与主机 CLI 构建 | ✅ 通过 | `edge/agent`、`host/ioctl`、`host/gamepad`、`vision/follow/cmd/simstep` |
| 协议单一真相源校验 | ✅ 通过 | `python3 scripts/gen-protocol.py --check` |
| 桌面/蓝牙自检 | ✅ 通过 | `desktop/main.py --self-test`、`btctl.py --self-test` |
| 生产代码格式 | ✅ 通过 | `gofmt -l firmware pkg edge host vision` 无输出 |
| 资源预算 | ✅ 通过 | 四车 Flash 49.5K–50.9K（≤63KB，余量 12.1K–13.5K）；静态 RAM 6.14K–6.22K（≤12KB） |
| **实车功能/安全** | **❌ 未验证** | 见 §6；没有一项实车通过记录 |

## 6. 实车清单（设计 §13.3，14 项 + 新能力 10 项）

> 以下每项都需要在实车上执行并回填。结果列只允许填“通过 / 失败 / 未执行”，
> 不得凭代码审查填“通过”。每条至少记录：日期、车（AkeMan/Arcade）、
> 电池电压、现象/数据、后续动作。

| # | 检查项 | 方法/判据 | 结果 | 现象/数据 | 后续动作 |
|--:|--------|-----------|------|-----------|----------|
| 1 | 上电、LED、OLED、UART boot 日志；DWT/PS2/MPU 初始化结果 | 上电看 LED 翻转 6 次；串口 115200 看日志；OLED 8 行；记录 DWT/PS2/MPU 状态 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 2 | PS2 连接/断开；START arm/disarm；SELECT 急停；失联停车与重新 arm | 插拔手柄；按 START/SELECT；行驶中拔接收器，计时到停车；重插后按 START | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填（目标：约 150ms 内停车/disarm） | 待填 |
| 3 | Manual 前进/后退/左转/右转；level 逐级；低速转向是否有效；IR 限速 | 每档 level 测试；低速打满方向；遮挡左/右 IR 看是否限到 30 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 4 | Line 直行/左弯/右弯/丢线（搜索/停车）；PID 不振荡 | 直线/弯道/移走线；观察 `E:`（AkeMan）/`Trk:`（Arcade）、停车/搜索；确认不左右摆 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填（先确认 `LineOrder`） | 待填 |
| 5 | 超声波距离与实际对比；4m/无效回波 | 卷尺对比 0.2/0.5/1/2/4m；遮挡/无回波看 `--`/`0xFFFF` | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 6 | 避障：左/右/双侧 IR、正前 35cm、四向扫描、45/90/180 原地差速转向、冷却 | 逐项放置障碍；计时扫描（约 1.1–1.2s）；记录转向角度/超时（全车统一 `STEER_ARCADE` 原地转，AkeMan 前轮回正） | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填（先标定 `YawSign`） | 待填 |
| 7 | MPU 偏航标定：右转符号、90° 误差、无 IMU 时间兜底 | 手动右转看 yaw 增减；转 90° 对比实际；拔 MPU 只靠超时 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填（记录 `YawSign`） | 待填 |
| 8 | Link：上位机驱动、锁存、500ms 超时、PS2 退出 | `ioctl mode link` + `arm 1` + 一次 `drive` 后停止发送：车应保持最后速度到 500ms 超时；再验证 `stop` 立即停车；按 L1/L2/R1/SELECT | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填（最后驱动锁存到 500ms/Stop/模式切换） | 待填 |
| 9 | 遥测与 OLED 一致；协议错误帧不影响控制 | 对比遥测 mode/flags/距离/line/enc 与 OLED；注入坏 CRC/噪声帧 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 10 | 连续运行 10 分钟：无复位、无 I2C 挂死、无 PS2 掉线不恢复 | 10 分钟循环行驶/避障；观察串口/OLED/LED；记录复位/卡死 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 11 | 两车分别烧录，互不影响 | 先烧 AkeMan 测，再烧 Arcade 测；确认串口/行为不串 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 12 | 无 PS2 上电：UI 显示 DISARMED 而非 failsafe；主机可进入 Link、SetReady(true) 驱动、Stop 急停、500ms 超时退出并 disarm | 不接手柄上电；`ioctl mode link`、`arm 1`、`drive`、`stop`；停止驱动等 500ms | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |
| 13 | 主机权限：非 Link 且 armed 时 SetPID/SetLevel/SetSpeedPID/SetClosedLoop/SetMaxPulses/舵机返回 BUSY；System.Stop 始终生效；PS2 SELECT 始终急停 | 手柄 arm 后发 `pid/level/speedpid/closedloop/maxpulses/servo`；各状态发 `stop`；按 SELECT | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填（期望 BUSY/NOT_ARMED） | 待填 |
| 14 | PS2 快速读取：单次 ≤5ms；拔掉手柄约 150ms 内停车；重新连接后必须按 START 才能 arm；armed 时不会触发 reconfig 长阻塞 | 示波器/GPIO 测单次读；拔手柄计时；重插后直接尝试驱动；armed 时观察无长阻塞 | ☐ 通过 ☐ 失败 ☐ 未执行 | 待填 | 待填 |

### 6.1 建议的测试顺序

1. 先做第 1、2、3 项：确认上电、安全/arm、手动基本可控。
2. 第 5、7 项：超声/MPU 标定，为 Auto 做准备。
3. 第 4 项：循迹 `LineOrder`/PID。
4. 第 6 项：避障（依赖 5/7）。
5. 第 8、12、13、14 项：Link/权限/PS2 时序。
6. 第 9、10、11 项：一致性、长稳、两车隔离。
7. 每项失败时先记录**现象和参数**，不要同时改多个参数；修完重跑该项及
   相关回归项。

### 6.2 新能力硬件检查（TB6612/速度环/DMA，未执行）

A1–A5 为审计修复引入的判据，A6–A10 为 TB6612/编码器闭环/OLED DMA 新增
判据；全部仍属**未实车验证**。执行后把结果填入本节或 §6 对应项。

| # | 检查项 | 方法/判据 | 结果 |
|--:|--------|-----------|------|
| A1 | OLED 整帧 DMA | 初始化含水平寻址/列页范围；每帧先 `0x21/0x22` 窗口，再 `0x40`+1024B，DMA 完成后 STOP；DMA 忙时不得有 PCA/MPU 事务；重烧后首帧 Init 成功（RecoverI2C） | ☐ 通过 ☐ 失败 ☐ 未执行 |
| A2 | DWT 解锁与计时 | 启动日志 `DWT enabled`；示波器测 Trig 10µs 与 Echo 回波；M3 未实现 `DWT_LAR=0xE0001FB0` 时写入被忽略属正常 | ☐ 通过 ☐ 失败 ☐ 未执行 |
| A3 | 编码器引脚校验 | 按左 TIM2=PA0/PA1、右 TIM3=PA6/PA7 接线；交换 A/B 只改计数方向；接错应在构造期 panic 而不是恒 0 | ☐ 通过 ☐ 失败 ☐ 未执行 |
| A4 | PS2 控制器类型 | 0x45 查询类型字节按 `DS2_*` 显示；模拟/数字模式与按键一致；Arcade 连续 3 次坏包才拆本地 presence | ☐ 通过 ☐ 失败 ☐ 未执行 |
| A5 | 超声 exactly-once | 每 50ms 先 `TryRead()` 再 `Trigger()`；无重复消费/丢事件；无效回波不覆盖最近有效值 | ☐ 通过 ☐ 失败 ☐ 未执行 |
| A6 | TB6612 20kHz/STBY + Sleep | 示波器测 PB8/PB9 **20kHz**；STBY 高；IN1/IN2 真值表；Stop=滑行、Brake=短路；秒表核对 `Sleep(5s)≈5s`（须已打 TIM1 节拍补丁） | ☐ 通过 ☐ 失败 ☐ 未执行 |
| A7 | 编码器方向/量程 | 手动前进时两轮 `encL/encR` 同号；开环满速实测 50ms 脉冲数，填入 `MaxPulses` | ☐ 通过 ☐ 失败 ☐ 未执行 |
| A8 | 闭环首次运行 | 架起车轮，`closedloop 0` 验证方向；`closedloop 1` 后小目标起步；急停/断编码器应锁存 `Stall` | ☐ 通过 ☐ 失败 ☐ 未执行 |
| A9 | 闭环速度阶跃 | 25%→50%→0 阶跃，记录超调/稳态误差/恢复时间；`SlewLimit`/PID 不振荡 | ☐ 通过 ☐ 失败 ☐ 未执行 |
| A10 | DMA 总线互斥 | 显示刷新期间转动舵机/读 MPU，无 I2C 挂死；连续 10 分钟无显示冻结 | ☐ 通过 ☐ 失败 ☐ 未执行 |

## 7. 回归记录模板

每次修改后追加一条：

```text
日期：
车：AkeMan / Arcade
提交：
构建：tinygo build exit=?；Flash=? / RAM=?
Host 测试：go test ... ?；Python：?
实车项：
  #1 ... 通过/失败/未执行；现象：
  #2 ...
结论：
后续：
```

## 8. 已知未验证项与风险

| 风险 | 影响 | 当前缓解/待办 |
|------|------|----------------|
| 全部实车项未验证 | 方向/时序/参数可能不符 | 逐项执行 §6，结果回填；不声称已调好 |
| Flash 余量 | 四车 40.5K–51.3K（≤63KB，余量 11.7K–22.5K），仍每次 `-size short` 对照 63KB 预算 | 见 §3 |
| OLED DMA 与共享 I2C | DMA 在途时 PCA/MPU 事务可能冲突；DMA 异常可能拉死总线 | `Busy()` 超时 abort + 阻塞回退；所有 I2C 访问先查 `hw.i2cBusy()`；待实车 A1/A10 |
| 编码器闭环未标定 | `MaxPulses/PID` 默认值可能振荡或误判堵转 | 首次 `closedloop 0`；实测 maxpulses；锁存 `FailsafeStall` 必须重新 arm |
| I2C 400kHz 线长/上拉 | OLED/PCA/MPU 异常、总线挂死 | 有界事务；显示 5 次失败关闭；必要时降到 100kHz |
| PS2 失联 disarm 后需重新 START | 操作不便 | `StopOnLinkLoss` 可配；实车确认（OI-03） |
| 避障扫描约 1.1–1.2s | 快速障碍反应慢 | `ScanSettleMs` 可调；无 1s/10s 硬超时（OI-11） |
| MPU 偏航符号/漂移 | 转向结束不准 | `YawSign` 标定；无 IMU 时间兜底 |
| 无看门狗 | 主循环卡死无法自动复位 | 未实现；10 分钟测试覆盖；是否加 IWDG 待定 |
| 电池/稳压器参数缺失 | 无法判断供电余量 | 需求 OI-08；实车前补录到 `hardware.md` §13 |

## 9. 相关文档

- 需求与 AC：[`requirements.md`](requirements.md)
- 实现/调参：[`implementation.md`](implementation.md)
- 协议：[`protocol.md`](protocol.md)
- 硬件：[`hardware.md`](hardware.md)
- 已知限制/未标定项：[`known-limitations.md`](known-limitations.md)
- 分析/资源基线：[`analysis.md`](analysis.md)
