# 双车固件需求基线（AkeMan / Arcade）

- 版本：1.8（2026-11-24）
- 状态：当前实现基线；可作为重新设计的需求输入
- 适用仓库：本仓库（根目录）
- 目标硬件：STM32F103C8T6（Blue Pill，64KB Flash / 20KB RAM）+ PCB V2
- 工具链：TinyGo 0.44.0 / Go 1.25.1 / `-target=bluepill`
- 正式入口：`firmware/app/akeman`、`firmware/app/arcade`
- 关联：现状见 [`analysis.md`](analysis.md)；设计与过程见 [`superpowers/specs/2026-11-24-flat-firmware-redesign-design.md`](superpowers/specs/2026-11-24-flat-firmware-redesign-design.md)（更早历史需求快照已移入 Git 历史）

> 本文使用稳定编号。`HR-*` 硬件需求、`IF-*` 接口需求、`FR-*` 功能需求、`NFR-*` 非功能需求、`AC-*` 验收标准、`OI-*` 开放问题。每条需求都给出可验证的判据；当前实现与需求不一致之处标为开放问题，而不是把现状写成“应该”。

## 1. 范围、术语、参考

### 1.1 范围

**包含：**

- 两辆 PCB V2 小车固件：AkeMan（完整车）与 Arcade（简易车）。
- 固件分层：`firmware/{board,control,comm,driver}`（`driver` 单数；超声=`sonar`，循迹=`line`）。
- 固件与上位机共享协议：`pkg/protocol`、`pkg/textfmt`。
- 上位机工具：`host/desktop`（canonical）、`edge/agent`（树莓派中枢）、`pkg/transport`、`host/ioctl`、`host/gamepad`、`host/bluetooth/btctl.py`（旧版 `host/gui`、`host/pi4b` 已归档至 `legacy/host/`）。
- 外设示例：`firmware/examples/*`（含 oled/oled_demo/bluetooth/ps2/motor/sonar/line/mpu/servo/servo_ps2/encoder），不参与生产构建。
- 安全、模式、避障、Link、显示、遥测、配置、构建与验证需求。
- 文档与提示词交付：`docs/*.md`、`CLAUDE.md`、`.claude/`（后者见 Task 20）。

**不包含：**

- 硬件改板、换 MCU、增加无线协议栈、增加 RTOS、文件系统、动态内存分配。
- 旧 `pkg/ioctrl` 22 字节协议的向后兼容。
- 实车参数标定结果本身（参数默认值在本文，实车结果写入 `verification.md`）。
- `host/gui/simulator.py` 的旧帧迁移（标注为历史参考）。
- `legacy/**`（含已迁入的旧 `pkg/*`、`sensor/*`）的修复（只归档，不续命）。

### 1.2 术语

| 术语 | 定义 |
|------|------|
| Armed | 操作者显式允许执行器输出；`Armed=true` 且 `Failsafe=false` 才允许电机/舵机运动 |
| Failsafe | 带原因的锁存停止位；置位后执行器强制 0/回中，必须显式重新 arm |
| Level | 全局速度档，0..`MaxLevel`（默认 90），步进 10；油门按 level 缩放，转向不按 level 缩放 |
| Manual / Line / Auto / Link | 四种顶层模式；Auto 仅 AkeMan 启用 |
| Line logical active | 循迹逻辑值 `true` = 检测到线；硬件低有效 GPIO 由驱动/硬件层取反 |
| LineError | 循迹误差：正数表示线在右侧，负数表示线在左侧；多路取平均 |
| Track `turn` | 正数右转，负数左转，范围 -100..100 |
| `throttle` | 正数前进，负数后退，范围 -100..100 |
| Tank turn | 左右轮反向、转向舵机中位的原地旋转 |
| Arc turn | 前轮打向目标方向、油门按配置的弧线转向 |
| Link | 上位机通过 UART 协议驾驶的模式；不要求 PS2 在线 |
| `counts/s` | 编码器每 **50ms** 增量换算后的每秒计数（×20），饱和到 int16 |
| SPSC | 单生产者单消费者；UART RX 只 `Push`，主环只 `Pop` |
| 整帧 DMA 显示 | 生产 OLED 用水平寻址 `0x40+1024B`，DMA1_Channel6/I2C1_TX；忙时丢帧、失败/超时回退阻塞 |
| PCB V2 | 当前两车硬件板；引脚以 `firmware/board` 为准 |

### 1.3 参考

- 扁平共享重构设计（含 As-built）：[`superpowers/specs/2026-11-24-flat-firmware-redesign-design.md`](superpowers/specs/2026-11-24-flat-firmware-redesign-design.md)
- 扁平重构实施计划：[`superpowers/plans/2026-11-24-flat-firmware-redesign.md`](superpowers/plans/2026-11-24-flat-firmware-redesign.md)
- 现状分析：[`analysis.md`](analysis.md)
- 文档索引：[`README.md`](README.md)
- 历史需求（更早快照已移入 Git 历史，不作为现行依据）
- 引脚真相：`firmware/board/board.go`
- 配置真相：`firmware/app/akeman/config.go`、`firmware/app/arcade/config.go`
- 协议真相：`pkg/protocol/schema.json`、`frame.go`、`commands_gen.go`、`telemetry.go`、`mailbox.go`

## 2. 产品概述

### 2.1 AkeMan（完整车）

- 底盘：Ackermann 类前轮转向 + 后轮差速；PCA9685 ch0 转向舵机；内侧轮按 turn 减速。
- 传感器：5 路循迹（Tracking5=PC1）、HC-SR04 + 扫描舵机 ch1、前向双 IR、MPU6050、双编码器。
- 模式：Manual（默认）、Line、Auto 避障、Link。
- 特色：避障 4 角扫描、IR 融合、45° 优先、Tank/Arc 转向、MPU 偏航结束、时间兜底。
- 遥测：默认 100ms 开启；OLED 8 行调试画面。

### 2.2 Arcade（简易车）

- 底盘：左右轮差速（`ArcadeMix`）；无转向舵机、无 IMU、无前向 IR。
- 传感器：5 路循迹（Tracking5=PC14）、HC-SR04 + 扫描舵机 ch1、双编码器。
- 模式：Manual、Line（默认）、Link；Auto 关闭（`AllowAuto=false`）。
- 特色：默认上电即循迹；Link 可用；遥测默认 100ms 开启。
- 注意：PCA9685 ch0 未接转向舵机；是否实际存在见 OI-01。

### 2.3 共同能力与差异

| 能力 | AkeMan | Arcade |
|------|--------|--------|
| 默认模式 | Manual | Line |
| 混控 | `AckermannMix` | `ArcadeMix` |
| 转向舵机 ch0 | 有（1.166/1.5/1.833ms + 50µs trim） | 无（`HasSteeringServo=false`） |
| MPU6050 | 有（YawSign=1，启动校准） | 无 |
| 前向 IR | 左右各一（PC15/PB1） | 无 |
| Auto 避障 | 允许 | 禁止 |
| 声呐舵机 ch1 | 有 | 有 |
| 循迹 | 有（Tracking5=PC1） | 有（Tracking5=PC14） |
| 编码器 | 有 | 有 |
| PS2 | 有 | 有 |
| OLED | 有 | 有 |
| Link | 允许 | 允许 |
| 遥测默认 | 开 | 开 |

## 3. 用例与角色

### 3.1 角色

| 角色 | 职责 |
|------|------|
| 操作者（PS2） | 上电、arm/disarm、切模式、手动驾驶、急停、调 level |
| 上位机操作员 | 通过 UART CLI/树莓派/GUI 读状态、急停、disarm 或 Link 时调参、Link 模式驾驶 |
| 标定/维护者 | 烧录、校准舵机中位/MPU/循迹顺序、调 PID、记录实车结果 |
| 开发者 | 修改控制/驱动/协议，运行 host 测试与两车构建，维护文档 |

### 3.2 用例

| ID | 角色 | 前置 | 主流程 | 成功判据 |
|----|------|------|--------|----------|
| UC-01 | 操作者 | 上电，未接 PS2 | 固件启动 → OLED 显示 `DISARMED` → 主环运行 → 每秒尝试重连 PS2 | 不进入 failsafe；电机 PWM=0；无 panic；UI 可读 |
| UC-02 | 操作者 | PS2 在线，Manual | START arm → 推 LY 前进 → LX 转向 → Triangle/Cross 调 level → SELECT 停车 | 油门=LY×level/100；转向=LX×100/100；SELECT 立即 disarm 停车回中 |
| UC-03 | 操作者 | 任意模式 | 按 START 切换 arm；按 SELECT 急停 | arm 仅在非 Link 有效；SELECT 任何模式都停车、disarm；Link 中 SELECT 退回 Manual |
| UC-04 | 操作者 | 已 arm | L2 切 Line → 放线 → 观察循迹 | 线在左/右时向对应方向修正；丢线按策略搜索/停车；>200ms 默认停车 |
| UC-05 | 操作者 | AkeMan，已 arm | R1/Square 切 Auto → 前方放障碍 | 350mm 或 IR 触发 → 停车 → 4 角扫描 → 选向 → 转向 → 冷却 → 继续巡航 |
| UC-06 | 上位机操作员 | UART 连接 | `mode link` → `arm 1` → `drive 40 10` 或 `wheel 30 -30` → `stop` | 非 Link 驱动被拒绝；Link+arm 后执行；500ms 无驱动帧自动停车 disarm 退回 Manual |
| UC-07 | 上位机操作员 | 非 Link 或 Link | `status`、`ping`、`sonar`；disarm 时 `pid/level/servo`；Link 中调参 | 只读/急停总可用；调参在 armed 非 Link 返回 BUSY；结果码与权限表一致 |
| UC-08 | 操作者 | 任意模式 | 按键切 Manual/Line/Auto（Auto 需允许） | 切模式一律 disarm、PID/line/avoid 复位、舵机回中；Auto 不允许时忽略/回 Manual |
| UC-09 | 操作者 | 已 arm，PS2 在线 | 拔掉 PS2 接收器 | 约 150ms 内停车、disarm、`PS2Lost` failsafe；重新连接后必须按 START 才可行驶 |
| UC-10 | 维护者 | 上电 | 阅读 OLED 8 行 | 模式/armed/PS2、距离/IR、油门/转向、level/循迹、误差/原始、编码器、避障相位/版本/原因可读 |
| UC-11 | 开发者 | 仓库 | `tinygo build` 两车、`go test` 纯包、`go build host` | 全部 exit 0；尺寸 ≤63,000 Flash / ≤12KB RAM |
| UC-12 | 标定者 | 实车 | 调 `SteeringTrimNs`、`LineOrder`、`YawSign`、PID、阈值 | 参数只改 `config.go`；记录到 `verification.md`；不改控制符号来“修方向” |
| UC-13 | 开发者 | 需求变更 | 新增模式/命令/驱动 | 纯逻辑放 `control`/`comm` 并加 host 测试；协议常量进 `pkg/protocol`；文档同步 |
| UC-14 | 验证者 | 固件 | 按 `verification.md` 实车清单逐项执行 | 每项通过/失败/现象/后续均有记录；未通过项不删除 |

## 4. 硬件需求（HR）

### 4.1 MCU 与调试

| ID | 需求 | 验证 |
|----|------|------|
| HR-MCU-01 | MCU 必须为 STM32F103C8T6（Cortex-M3，72MHz 典型），Flash 64KB、RAM 20KB | `tinygo build -target=bluepill` 成功；`-size short` 不超预算 |
| HR-MCU-02 | 必须保留 SWD（PA13/PA14）；固件启动关闭 JTAG 以释放 PA15/PB3/PB4 | 板级初始化调用 `board.DisableJTAG()`；SWD 可连接 |
| HR-MCU-03 | 两车必须共用同一 MCU/板级引脚模型（两车共板，Tracking5 均为 `PC14`） | `firmware/board.Akeman` 与 `board.Arcade` 引脚一致 |

### 4.2 引脚

| ID | 需求 | 验证 |
|----|------|------|
| HR-PIN-01 | 电机 PWM 使用 TIM4 PB8/PB9；方向 PB15/PB14/PB13/PB12 | `board.go` 与接线一致；两车构建 |
| HR-PIN-02 | 编码器：左 TIM2 PA0/PA1，右 TIM3 PA6/PA7，四倍频 | 上电后 `Get()` 有增量；实车 |
| HR-PIN-03 | 超声 Trig PB10 / Echo PB11；DWT 中断测宽 | 实车距离与卷尺对比 |
| HR-PIN-04 | 前向 IR：左 PC15、右 PB1，仅 AkeMan；低有效、上拉 | 遮挡时读数变化；AkeMan 50ms 轮询 |
| HR-PIN-05 | PS2：CLK PA5、SEL PA4、CMD PA3、DAT PA2 | 手柄可配置/读取；实车 |
| HR-PIN-06 | 循迹 5 路：T1 PA15、T2 PB3、T3 PB4、T4 PB5、T5 PC14（两车共板）；低有效、上拉 | 放线时对应位为 1（逻辑有效）；实车 |
| HR-PIN-07 | I2C1：SCL PB6、SDA PB7，400kHz | OLED/PCA/MPU 可访问 |
| HR-PIN-08 | UART1：PA9/PA10，115200 8N1 | 上位机可收发 |
| HR-PIN-09 | 板载 LED 使用 `machine.LED`（Blue Pill PC13） | 启动闪烁 6 次 |

### 4.3 电源

| ID | 需求 | 验证 |
|----|------|------|
| HR-PWR-01 | MCU 逻辑 3.3V；PCA9685/舵机 5V 供电；电机由电池经 H 桥供电；所有地必须共地 | 万用表/示波器检查；舵机与 MCU 共地 |
| HR-PWR-02 | 双电机 + 双舵机同时动作/堵转时，5V/3.3V 不得跌落至 MCU 复位阈值以下 | 实车堵转测试；示波器看 5V/3.3V；不得复位 |
| HR-PWR-03 | 舵机电源与逻辑电源应有去耦/足够线径；禁止从 MCU 3.3V 直接给舵机供电 | 接线检查；实车负载测试 |
| HR-PWR-04 | 电池化学体系、标称电压、容量、稳压器件型号必须记录在 `hardware.md` | 当前仓库未记录 → OI-08；交付前补齐 |

### 4.4 传感器

| ID | 需求 | 验证 |
|----|------|------|
| HR-SEN-01 | 5 路循迹为数字量、低有效、上拉输入；车头最左/最右物理顺序可配置 | 遮挡测试；`LineOrder` 标定 |
| HR-SEN-02 | HC-SR04 类超声：Trig 10µs 高脉冲；Echo 回波宽度由 DWT 测量；量程至少 20–4000mm | 卷尺对比；`TryRead()` 单次消费 |
| HR-SEN-03 | 前向 IR 仅 AkeMan；低有效；50ms 轮询即可去抖 | 遮挡左/右分别触发；UI/遥测可见 |
| HR-SEN-04 | MPU6050 仅 AkeMan；I2C 0x68；偏航轴可配（Y/Z）与符号可配；启动静止校准 | 校准成功才 `IMUOK=true`；无 MPU 时避障时间兜底 |
| HR-SEN-05 | 编码器为 AB 正交、上拉输入；TIM2/TIM3 四倍频计数；16 位回绕必须处理 | 手转车轮计数正负正确；长时间运行不回绕错乱 |
| HR-SEN-06 | 超声无效回波（无回波/超时）不得覆盖最近一次有效距离；有效窗 150ms | 无效时遥测 0xFFFF、UI `--`；有效值保持 ≤150ms |

### 4.5 执行器

| ID | 需求 | 验证 |
|----|------|------|
| HR-ACT-01 | 双路直流电机由 **TB6612FNG**（PWM + 双 IN + STBY）驱动；IN1/IN2 真值表：1/0 正转、0/1 反转、0/0 滑行、1/1 短路刹车；`Stop()` 滑行、`Brake()` 刹车 | 两轮正反转正确；`-100..100` 可调；STBY 为高 |
| HR-ACT-02 | 电机 PWM 使用 TIM4，默认 **20kHz**；TinyGo 系统节拍须迁到 TIM1（与 TIM4 PWM 冲突）；速度百分比 0..100 映射到占空比；STBY 可选 GPIO（默认硬件上拉） | 示波器测 20kHz；秒表核对 Sleep；实车噪声/发热可接受 |
| HR-ACT-03 | AkeMan 转向舵机接 PCA9685 ch0；脉宽标定 1.166ms / 1.5ms / 1.833ms，中位 trim +50µs；机械端点不得被软件越过 | 实车左右满舵不顶死；`turn=0` 与停车同中位 |
| HR-ACT-04 | 两车声呐舵机接 PCA9685 ch1；逻辑角 0..180°，90° 为车头正前；50Hz 周期 | 0/90/180° 与车头方向一致；自动退出回 90° |
| HR-ACT-05 | Arcade 不安装/不使用 ch0 转向舵机（`HasSteeringServo=false`）；若实车有舵机需改配置并验证（OI-01） | 实车确认；配置开关可改 |

### 4.6 I2C / UART / PS2 / 舵机电气

| ID | 需求 | 验证 |
|----|------|------|
| HR-I2C-01 | I2C1 400kHz；OLED SSD1306 0x3C、PCA9685 0x40、MPU6050 0x68 共用；必须有上拉与共地 | `i2cdetect` 类扫描/实车；三器件可同时工作 |
| HR-I2C-02 | 单次 I2C 事务必须有界：OLED 整帧 `0x40+1024B`（DMA 非阻塞/阻塞回退）、PCA 4B、MPU 14B 读；DMA 在途时其他事务必须跳过 | 代码审查；实车 A1/A10 |
| HR-UART-01 | UART1 115200 8N1；TTL 电平（蓝牙模块/树莓派需电平兼容） | 上位机 `ping` 有响应；长时间无丢帧 |
| HR-PS2-01 | PS2 接收器四线软件 SPI；依赖 DWT 微秒延时；3.3V 兼容 | 手柄配置成功；`ReadGamepadFast` 单次 ≤5ms |
| HR-PS2-02 | PS2 摇杆原始 0..255 映射为约 ±90（不是 ±100）；死区 118..138 归零 | `GetStick` 输出范围；OI-06 |
| HR-SERVO-01 | PCA9685 输出 50Hz；`SetAngle` 用 0.5–2.5ms；转向 `SetPulse` 夹在配置的 `MinPulseNs..MaxPulseNs` | 示波器测脉宽；实车不越界 |
| HR-DBG-01 | 板载 LED 用于启动指示；OLED 用于 8 行调试；SWD 可用于烧录/调试 | 上电可见；SWD 可连 |

## 5. 接口需求（IF）

### 5.1 引脚接口

| ID | 接口 | AkeMan | Arcade | 方向/有效电平 |
|----|------|--------|--------|----------------|
| IF-PIN-01 | 电机 PWM A/B | PB8/PB9（TIM4） | 同左 | 输出 |
| IF-PIN-02 | 电机方向 AIN1/AIN2/BIN1/BIN2 | PB15/PB14/PB13/PB12 | 同左 | 输出 |
| IF-PIN-03 | 编码器左 A/B | PA0/PA1（TIM2） | 同左 | 输入上拉 |
| IF-PIN-04 | 编码器右 A/B | PA6/PA7（TIM3） | 同左 | 输入上拉 |
| IF-PIN-05 | 超声 Trig/Echo | PB10/PB11 | 同左 | 输出/输入下拉 |
| IF-PIN-06 | IR 左/右 | PC15/PB1 | 不使用 | 输入上拉，低有效 |
| IF-PIN-07 | PS2 CLK/SEL/CMD/DAT | PA5/PA4/PA3/PA2 | 同左 | 软件 SPI |
| IF-PIN-08 | 循迹 T1..T4 | PA15/PB3/PB4/PB5 | 同左 | 输入上拉，低有效 |
| IF-PIN-09 | 循迹 T5 | PC14 | PC14 | 输入上拉，低有效 |
| IF-PIN-10 | I2C1 SCL/SDA | PB6/PB7 | 同左 | 400kHz |
| IF-PIN-11 | UART1 TX/RX | PA9/PA10 | 同左 | 115200 |
| IF-PIN-12 | LED | `machine.LED`（PC13） | 同左 | 输出 |

### 5.2 I2C 接口

| ID | 需求 |
|----|------|
| IF-I2C-01 | 总线：I2C1，400kHz，7 位地址；所有事务在主循环执行，禁止跨 goroutine 并发访问 |
| IF-I2C-02 | SSD1306：0x3C；水平寻址（`0x20 0x00`、列 0..127、页 0..7）；整帧 `0x40 + 1024B`，优先 DMA1_Channel6/I2C1_TX，不可用时阻塞发送；DMA 在途时其他 I2C 事务必须跳过 |
| IF-I2C-03 | PCA9685：0x40；50Hz 周期；`SetPulse` 写 12 位 off tick；通道 0..15，越界忽略 |
| IF-I2C-04 | MPU6050：0x68；一次读 14B（加速度 6 + 温度 2 + 陀螺 6）；`Healthy` 由最近一次读成功决定 |
| IF-I2C-05 | I2C 失败不得阻塞主循环；OLED 连续 5 次失败后停用显示；MPU 失败 `IMUOK=false`，避障退化时间兜底 |

### 5.3 UART 协议接口

| ID | 需求 |
|----|------|
| IF-UART-01 | 物理层：UART1，115200 8N1，TTL；默认上位机端口：蓝牙 `/dev/rfcomm0`，树莓派 `/dev/serial0` |
| IF-UART-02 | 帧：`AA 55 VER(0x01) TYPE DEV CMD SEQ LEN PAYLOAD... CRC8 TAIL(0xED)`；CRC-8 poly 0x07 init 0 覆盖 VER..PAYLOAD；LEN 0..32；最大 42B |
| IF-UART-03 | TYPE：0x01 REQ、0x02 RSP、0x03 EVT；响应回填请求的 DEV/CMD/SEQ；遥测为 EVT `System.Telemetry` |
| IF-UART-04 | 接收：唯一 RX goroutine 逐字节 `Decoder.Feed`，完整帧 `mailbox.Push`；不写 UART、不碰硬件 |
| IF-UART-05 | 发送：唯一主环 `uart.Write`；应答/遥测使用固定栈缓冲，不分配 |
| IF-UART-06 | 坏帧/截断/噪声：解码器回到寻找 `AA 55`，不得 panic；LEN>32 丢弃 |
| IF-UART-07 | 设备/命令/结果码必须与 `pkg/protocol` 一致；golden：`System.Ping` seq `0x2A` → `AA 55 01 01 00 01 2A 00 0C ED` |

### 5.4 PS2 接口

| ID | 需求 |
|----|------|
| IF-PS2-01 | 四线：CLK(PA5)/SEL(PA4)/CMD(PA3)/DAT(PA2)；主机拉低 SEL 启动一次 9 字节交换；依赖 DWT µs 延时 |
| IF-PS2-02 | 快速读：每 50ms 一次，单次 0x42，失败立即返回 false，不重试、不 reconfig；重配置只在 disarmed、≤1 次/秒 |
| IF-PS2-03 | 摇杆：模拟模式才有效；`(raw-128)*90/128`，118..138 死区归零；`LY` 与 `RY` 均在硬件层取反使前推为正 |
| IF-PS2-04 | 按键：`Buttons` 为当前按下掩码，`Pressed` 为边沿脉冲（仅读包那一拍有效）；SELECT/START/L1/L2/R1/R2/Triangle/Cross/Square 语义见 FR-SAFE/MAN/TRK。 |

## 6. 功能需求（FR）

### 6.1 FR-BOOT：启动与初始化

| ID | 需求 | 验证 |
|----|------|------|
| FR-BOOT-01 | 上电顺序：关闭 JTAG（保留 SWD）→ 配置 UART/LED → 启动闪烁 6 次 → DWT → 构造硬件 → PS2 握手 →（AkeMan）MPU 探测/校准 → 初始化状态 → 启动 RX goroutine → 主循环 | 代码审查 + 实车启动日志 |
| FR-BOOT-02 | 启动指示灯：LED 翻转 6 次（约 600ms）；之后由 UI/业务决定 | 实车观察 |
| FR-BOOT-03 | 初始状态：`Armed=false`、`Failsafe=false`、`Reason=None`、`Level=0`、`TelemetryEnabled=true`、`Avoid=Idle`；模式取 `DefaultMode`（AkeMan=Manual，Arcade=Line） | `TestNewState`；实车 UI `DISARMED` |
| FR-BOOT-04 | PS2/MPU/OLED 缺失均不致命：PS2 缺失保持 disarmed 并定期重连；MPU 缺失 `IMUOK=false`；OLED 失败关闭显示；主环继续 | 拔掉对应器件启动；`TestNewReturnsConfigureError` 等 |
| FR-BOOT-05 | MPU 校准：`New` 成功后先 `Update()` 探测；健康才等待 2s 并 `Calibrate()`；只有校准成功才锁存 `IMUOK` 可信；失败本次上电不再信任 | 代码审查 + 实车；`mpuCalibrated` 逻辑 |
| FR-BOOT-06 | UART RX goroutine 必须在硬件构造完成后启动；它只解析并入 mailbox，不直接访问 PCA9685/OLED/电机 | 代码审查；无 nil panic |
| FR-BOOT-07 | 启动日志至少包含固件名、DWT 状态、（AkeMan）MPU 状态；不得使用 `strconv`/`fmt` 产生大量 Flash | 串口观察；`grep` 无 `strconv`/`fmt` |

### 6.2 FR-SAFE：安全与执行器门

| ID | 需求 | 验证 |
|----|------|------|
| FR-SAFE-01 | **唯一最终安全门**：任何**运动**输出（左右轮/转向/声呐扫描）只有 `Armed && !Failsafe` 才允许；不满足时左右轮 0、转向中位、声呐 90°。所有模式/FSM 不得绕过。**显式例外**：主机在 `!Armed 或 Link` 下的舵机定位（FR-ACT-04/08）是允许的调参动作，不产生运动；运动仍严格 armed-only | `ApplySafety` + `hw.ApplyDrive`；`TestSafetyGate`、`TestApplySafety`、`TestActuatorActionsWhileDisarmed` |
| FR-SAFE-02 | 上电不自动 arm；未接 PS2 不算 failsafe，只显示 `DISARMED`；电机 PWM=0、方向脚低 | `TestBootNoPS2IsNotFailsafe`；实车 |
| FR-SAFE-03 | 非 Link 下 PS2 连续 3 次快速读失败（约 150ms，50ms 周期）→ `PS2OK=false`、`Failsafe=true`、`Reason=PS2Lost`；`StopOnLinkLoss=true` 时同时 `Armed=false`；立即停车、转向/声呐回中 | `TestPS2LossDisarms`、`TestUpdateSafetyPS2LossStopsLine` |
| FR-SAFE-04 | PS2 恢复不自动 arm，且只清除 `PS2Lost` 锁存：一次成功读取仅在 `Reason==PS2Lost` 时清 `Failsafe`/`Reason`；`Disarmed`/`LinkLost` 等其它原因保持。默认 `StopOnLinkLoss=true` 时车辆已 disarmed，操作者必须重新按 START（非 Link）。START 清除所有锁存原因。`StopOnLinkLoss=false` 时 `PS2Lost` 期间保持 Armed，恢复后回到 READY | `TestPS2SuccessClearsLostButKeepsDisarmed`、`TestPS2SuccessKeepsOtherFailsafe`、`TestStartClearsFailsafeAndArms` |
| FR-SAFE-05 | SELECT 是电平触发急停，优先级最高：任何模式立即停车、disarm、`Failsafe=true`、`Reason=Disarmed`；Link 中同时退出到 Manual | `TestUpdateSELECTStops`、`TestLinkSelectExitsAndStops` |
| FR-SAFE-06 | START 在非 Link 下切换 arm：arm 时清 `Failsafe`/`Reason`；disarm 时只清 `Armed`（不清 `Failsafe`/`Reason`）。Link 中 START 被忽略（arm 由主机 `SetReady` 决定） | `TestStartTogglesOff`、`TestLinkStartIgnored` |
| FR-SAFE-07 | 被接受的切模式（按键；主机在 disarmed 非 Link 或 Link 中发出的 `SetMode(0/1/2)`；任意状态下的 `SetMode(Link)`）一律 `Armed=false`、PID `Reset()`、Line/Avoid 清空、舵机由安全帧回中；操作者需重新 START。被拒绝的主机模式请求不改变状态（FR-SAFE-08） | `TestModeSwitchDisarms`、`TestSetModeResetsAndFallsBack` |
| FR-SAFE-08 | 模式拒绝与回退分离：主机 `SetMode` 非法值返回 `BAD_PARAM`、不支持的 Auto/Link 返回 `UNSUPPORTED`、非 Link armed 的 `SetMode(0/1/2)` 返回 `BUSY`，三者都不改变 `control.State`；`control.SetMode` 是唯一回退路径（PS2 按键/控制层兜底）。非法模式号（>3）回退 Manual 并锁存 `FailsafeModeChange`，但该路径只经控制 API/测试兜底可达：生产 host `SetMode` 对 >3 返回 `BAD_PARAM` 且不改状态，PS2 只产生合法模式，因此它不是正常生产回退；合法但不支持的 Auto/Link 只回退 Manual，不额外锁存。`FailsafeProtocol` 仍预留未使用（OI-20） | `TestSetModeResetsAndFallsBack`、`TestSetModeUnsupportedByConfig`、`TestSetModeRequiresDisarmOutsideLink`、`TestSetModeInvalidModeLatchesFailsafe` |
| FR-SAFE-09 | Link 模式无有效 `SetDrive`/`SetWheel` 超过 `LinkTimeoutMs`（默认 500ms；从进入 Link 或最后驱动命令计；配置 ≤0 仍回退 500ms，超时不会关闭）→ 停车、disarm、`Reason=LinkLost`、退回 Manual、PID/Line/Avoid 复位 | `TestLinkTimeoutStopsAndExits`、`TestLinkTimeoutUsesHostOrLinkStart`、`TestLinkTimeoutZeroUsesDefault` |
| FR-SAFE-10 | 所有运动输出先 `Clamp100(-100..100)`；电机驱动不得使用 `-1` 哨兵；安全停车时舵机中位/声呐 90° | `TestClamp100`、`TestApplySafety`；代码审查 |
| FR-SAFE-11 | Failsafe 是带原因的锁存位：`Disarmed`（SELECT/Stop）、`PS2Lost`、`LinkLost`、`ModeChange`（仅控制 API/测试传入非法模式号 >3 时锁存；生产 host 拒绝 >3、PS2 只发合法模式）当前实际使用；`Protocol` 预留未使用（OI-20）。上电是 `Failsafe=false/Reason=None`，不是锁存 `Disarmed`。进入 Link 只清 `PS2Lost`；`SetReady(true)` 清全部锁存并 arm；清除不等于自动 arm；`SetReady(false)` 只清 `Armed`，不清 `Failsafe`/`Reason` | `TestNewState`、`TestStop`、`TestPS2Success...`、`TestSetModeLinkEntryAndExit`、`TestSetModeLinkEntryKeepsOtherFailsafes` |
| FR-SAFE-12 | 主机 `System.Stop`/`Chassis.Stop` 始终接受：立即停车、disarm、`Reason=Disarmed`；Link 中保持 Link 并重启 500ms grace，主机可再 `SetReady(true)` | `TestStopAlwaysAccepted`、`TestChassisStopAlwaysAcceptedAndDisarms`、`TestSetReadyClearsLinkLost` |
| FR-SAFE-13 | 避障 FSM 每拍读取 `Armed`；失联/未 arm 立即回 Idle 并输出 0；执行器层仍兜底 | `TestAvoidDisarmStopsTurn`、`TestUpdateAutoDisarmOnPS2Loss` |

### 6.3 FR-MAN：Manual 模式

| ID | 需求 | 验证 |
|----|------|------|
| FR-MAN-01 | 油门：`throttle = LY × level / 100`；`LY`/`RY` 均在硬件层取反，前推为正；`level` 0..90 | `TestManualLevelAndTurn` |
| FR-MAN-02 | 转向：`turn = LX × SteeringGainPct / 100`（默认 100）；**不乘 level**，低速也能打满方向 | `TestManualLevelAndTurn`、`TestManualGainAndIRClamp` |
| FR-MAN-03 | 前向 IR 左/右任一触发且 `throttle > IRThrottleLimit(30)` → 油门限到 30；不刹停；倒车不受限 | `TestManualGainAndIRClamp` |
| FR-MAN-04 | 右摇杆 RY 控制声呐舵机：`angle=(RY+100)×180/200`，钳位 0..180；0 为 90°；PS2 ±90 范围对应约 9..171° | `TestManualSonarAngleMapping` |
| FR-MAN-05 | 轮速按车种混控：AkeMan `AckermannMix`（内侧减速，倒车按幅值）；Arcade `ArcadeMix`（超 100 同步缩放） | `TestAckermannMix`、`TestArcadeMixNormalizes`、`TestMixesSaturate` |
| FR-MAN-06 | Manual 与其它模式一样经过 `ApplySafety`；未 arm/失联时无运动输出 | `TestSafetyGate` |
| FR-MAN-07 | AkeMan 输出 `Steering=turn` 供 ch0；Arcade 无转向舵机，`Steering` 不写硬件 | 代码审查；实车 |

### 6.4 FR-TRK：Line 循迹

| ID | 需求 | 验证 |
|----|------|------|
| FR-TRK-01 | 循迹每 10ms 更新一次；5 路 GPIO 每拍读取 | `ReadInputs`；实车 |
| FR-TRK-02 | 硬件层把低有效原始电平取反为逻辑有效：`Line[i]=!raw[i]`；`true`=检测到线 | 代码审查；放线测试 |
| FR-TRK-03 | 误差权重默认 `Tracking1Leftmost`：`[-200,-100,0,100,200]`；若 Tracking1 实际在最右，`LineTracking1Rightmost` 取反；多路取平均 | `TestLineErrorOrders`、`TestLineErrorCenterAverageAndReversed` |
| FR-TRK-04 | 符号契约：正误差=线在右；正 turn=右转；线在左必须左转。不得靠改 PID 符号“修方向” | `TestLineLeftTurnsLeft`、`TestLineTurnSign` |
| FR-TRK-05 | 丢线 ≤`LineLostMs(200ms)`：沿上次误差符号外推 ±300；上次误差为 0 时保持 0；油门降为 `level/2` | `TestLostLineKeepsLastSign`、`TestUpdateLineTracksLostTimeAndRecovery` |
| FR-TRK-06 | 丢线 >200ms：默认 `SearchThenStop` 停车；`Continue` 持续半速搜索；`Stop` 一丢线立即停车；重新看到线恢复 | `TestLineLostLineSearchThenStop`、`TestLineLostLineContinue`、`TestLineLostLineStopIsImmediate` |
| FR-TRK-07 | PID：`Kp=300,Ki=0,Kd=800(AkeMan)/0(Arcade)`，`maxIntegral=100000`；`ComputeError` 输入“目标-当前”，正误差→正输出；输出缩放 1000 | `TestPIDComputeError`、`TestPIDIntegralClamp`、`TestPIDDerivative` |
| FR-TRK-08 | 转向：`raw=ComputeError(err)/1000`；`maxTurn=clamp(level×2,30,100)`；`turn` 钳到 ±maxTurn | `TestLineTurnClampsToLevelRange` |
| FR-TRK-09 | 有线时油门=`level`；声呐舵机保持 90° | 代码审查；实车 |
| FR-TRK-10 | 切模式、Link 超时退出时 `PID.Reset()`；当前丢线停车未显式 Reset（OI-17） | `TestSetModeResetsAndFallsBack`、`TestLinkTimeoutStopsAndExits` |
| FR-TRK-11 | Tracking5 必须按车种：AkeMan=PC1，Arcade=PC14；不得混用 | `board.go`；实车 |
| FR-TRK-12 | Line 输出同样经过安全门；未 arm/PS2 失联立即停车 | `TestUpdateSafetyPS2LossStopsLine` |

### 6.5 FR-AUTO：自动避障（仅 AkeMan）

| ID | 需求 | 验证 |
|----|------|------|
| FR-AUTO-01 | 仅 `AllowAuto=true` 的车可用。Arcade（`AllowAuto=false`）无论非 Link 还是 Link，按 R1/Square 均忽略；主机 `SetMode(Auto)` 返回 `UNSUPPORTED` 且状态不变 | `TestSquareRequiresAllowAuto`、`TestSetModeAutoUnsupported`、`TestLinkModeKeyExits` |
| FR-AUTO-02 | 触发条件：`SonarValid && 0 ≤ dist < ObstacleDistThresholdMM(350)` 或左/右 IR 任一触发 | `TestAvoidScanAndTurn`、`TestAutoCruiseAndAvoid` |
| FR-AUTO-03 | FSM：Idle → Stopping(100ms) → 4×[ScanSet → ScanSettle(250ms) → ScanSample] → Choose → Turn → Cooldown(300ms) → Idle；扫描期间每 50ms 仍调用超声 `Trigger()`（与协议命令 `System.Ping` 无关） | `TestAvoidScanAndTurn`；代码审查 |
| FR-AUTO-04 | 扫描角顺序 `[180,135,45,0]`（左90/左45/右45/右90），中心 90°；每角等待 `ScanSettleMs=250ms` 后采样 | `TestAvoidScanAndTurn` |
| FR-AUTO-05 | 采样有效窗 150ms；无效/无回波记 999mm；最近有效距离由硬件保存，`-1` 不得覆盖 | 代码审查；`TestAvoidScanAndTurn` |
| FR-AUTO-06 | IR 融合：左 IR 将 0/1 扇区（左90/左45）置 0；右 IR 将 2/3（右45/右90）置 0 | 代码审查 + 实车 |
| FR-AUTO-07 | 选向：取最大距离；当最优是 90° 外侧扇区时，若相邻 45° 方向与其差 ≤`AvoidPrefer45HysteresisMM(100mm)`，改选 45°；减少过度转向 | 代码审查 + 实车 |
| FR-AUTO-08 | 四向都 <350mm → 180° 调头；默认向左；若仅左侧 IR 触发则向右（远离障碍侧） | `TestAvoidAllBlockedTurns180`；代码审查 + 实车 |
| FR-AUTO-09 | 转向：默认 `Tank`（`TankTurnSpeedPct=50`，前轮中位，左右轮反向）；可选 `Arc`（`ArcTurnThrottlePct=60`，前轮打向目标，Ackermann 混控）；目标 45/90/180° | `TestAvoidTurnTimeFallback`；实车对比 |
| FR-AUTO-10 | 结束条件：IMU 健康时按偏航 `(yaw-start)×YawSign` 与目标（容差 `TurnToleranceCentiDeg=500`，即 5°）；否则/同时按超时 45°=2.5s、90°=3s、180°=4s | `TestAvoidTurnTimeFallback`；实车标定 |
| FR-AUTO-11 | 无 IMU/未校准/`YawSign=0`：只用时间兜底，不得卡死或无限旋转 | `TestAvoidTurnTimeFallback` |
| FR-AUTO-12 | 冷却 300ms 后回 Idle；冷却期不动轮；防重复触发 | `TestAutoCruiseAndAvoid` |
| FR-AUTO-13 | 任意阶段 disarm/PS2 失联 → 立即 Idle、输出 0、声呐回 90°；不等超时 | `TestAvoidDisarmStopsTurn`、`TestUpdateAutoDisarmOnPS2Loss` |
| FR-AUTO-14 | Idle 时按 `level` 直行巡航（左右轮同速），不转向 | `TestAutoCruiseAndAvoid` |
| FR-AUTO-15 | 扫描必须有界：当前 100ms 停车 + 每角 10ms 设置 + 250ms settle，4 角约 1.1–1.2s；设计中的单角 >1s/整体 >10s 硬超时未实现（OI-11） | 代码审查；实车计时 |

### 6.6 FR-LINK：UART Link 模式

| ID | 需求 | 验证 |
|----|------|------|
| FR-LINK-01 | 进入：主机 `System.SetMode(Link)`（`AllowLink=true` 默认）；不要求 PS2 在线；进入时只清 `PS2Lost`（`Disarmed`/`LinkLost`/`Protocol` 等锁存保留）、记录 `LinkStartMs`，但保持 disarmed 等 `SetReady(true)` | `TestSetModeLinkEntryAndExit`、`TestSetModeLinkEntryKeepsOtherFailsafes`、`TestLinkIgnoresPS2` |
| FR-LINK-02 | arm：仅 Link 中 `System.SetReady(true)` 可 arm；清除全部锁存原因并刷新 `LinkTimeoutMs` grace；`SetReady(false)` 可随处 disarm，只清 `Armed` 不清锁存 | `TestSetReadyOutsideLinkRejected`、`TestSetReadyClearsLinkLost`、`TestSetReadyFalseDisarms` |
| FR-LINK-03 | 驱动：`Chassis.SetDrive(throttle,turn)` 或 `SetWheel(left,right)` 仅在 Link 且 armed 时接受；同批最后一条驱动命令生效；非 Link 返回 UNSUPPORTED，未 arm 返回 NOT_ARMED | `TestDriveOnlyInLink`、`TestDriveInLinkRequiresArmed`、`TestWheelPermissionsAndValues` |
| FR-LINK-04 | 超时：从 `max(最后驱动时间, LinkStartMs)` 起超过 `LinkTimeoutMs`（默认 500ms；配置 ≤0 也回退 500ms，永不关闭）无驱动 → 停车、disarm、LinkLost、退回 Manual、复位控制器 | `TestLinkTimeoutStopsAndExits`、`TestLinkTimeoutUsesHostOrLinkStart`、`TestLinkTimeoutZeroUsesDefault` |
| FR-LINK-05 | Link 中 PS2：START 忽略；有效模式键（`L1`/`L2`/`R1`/`Square`，受 `DisallowLine`/`AllowAuto` 约束）退出 Link 并 disarm；SELECT 急停并退出到 Manual | `TestLinkStartIgnored`、`TestLinkModeKeyExits`、`TestLinkSelectExitsAndStops` |
| FR-LINK-06 | Link 中 `System.Stop`/`Chassis.Stop`：停车、disarm、`Reason=Disarmed`，但仍留在 Link；重启 grace，主机可再 `SetReady(true)` | `TestStopAlwaysAccepted`、`TestSetReadyClearsLinkLost` |
| FR-LINK-07 | Link 期间忽略 PS2 健康状态（可无手柄）；但 PS2 SELECT 仍有效 | `TestLinkIgnoresPS2`、`TestLinkSelectExitsAndStops` |
| FR-LINK-08 | 驱动命令按车种混控：Drive 用 `mixWheels`；Wheel 直接给左右轮。最后一条被接受的 Drive/Wheel 在 Handler 中锁存，armed Link 期间每拍回放（20Hz 主机不再产生 10ms 脉冲 + 40ms 停车）；直到更新的驱动命令、`Stop`、`SetReady`、模式切换/退出 Link 或超过 `LinkTimeoutMs`（默认 500ms）才清除。被拒绝的驱动不更新锁存。**Link 心跳只由** Drive/Wheel（含被拒绝的帧）、`SetMode(Link)`、`SetReady(true)` 刷新；Ping/Status/SetTelemetry/调参帧不保活，超时同样作用于 disarmed Link | `TestLinkDriveAndWheel`、`TestLatchedDriveReplaysAcrossBatches`、`TestStopClearsLatchedDrive`、`TestDisarmAndModeChangeClearLatchedDrive` |
| FR-LINK-09 | Link 不写入 Flash；`AllowLink` 可在配置中关闭；关闭时 `SetMode(Link)` 返回 UNSUPPORTED 且状态不变 | `TestSetModeUnsupportedByConfig` |

### 6.7 FR-ACT：执行器

| ID | 需求 | 验证 |
|----|------|------|
| FR-ACT-01 | TB6612：`SetSpeed(left,right)` 接收 -100..100；`Direction` 按真值表给出 IN1/IN2；`Duty` 做 `mag*top/100`；无 `-1` 哨兵；越界 clamp；`Stop`=滑行、`Brake`=短路 | 代码审查；`TestDirectionTruthTable`、`TestDuty`、`TestNormalize` |
| FR-ACT-02 | 初始化完成后，运行时电机写入只在 `hw.ApplyDrive`（写 `PWML/PWMR`；构造阶段 `newHardware` 额外 `motor.Stop()`）；`Armed && !Failsafe` 才 `SetSpeed`，否则 `Stop()`。速度环输出在安全门之后计算，堵转锁存撤销武装并置 `FailsafeStall` | 代码审查；`TestSafetyGate`、`TestUpdateStallLatchesFailsafe` |
| FR-ACT-03 | 转向舵机：`TurnPulseNs` 以 `MidPulseNs+TrimNs` 为中位；`turn=-100/+100` 固定到 `MinPulseNs`/`MaxPulseNs`；`turn=0` 与停车同一中位；AkeMan trim=50,000ns | `TestTurnPulseNs` |
| FR-ACT-04 | 主机 `Steering.SetAngle` 把 0..180 映射到标定转向范围；`SetPulse` 线单位 µs，固件先把 µs 夹到标定 `MinPulseNs..MaxPulseNs` 再换算 ns；`Center` 回中；均不得越过机械端点。Arcade `HasSteeringServo=false` 时三条命令返回 `UNSUPPORTED` | `TestActuatorActionsWhileDisarmed`、`TestSteeringUnsupportedWithoutServo`、`TestSteeringPulseClampsToServoRange` |
| FR-ACT-05 | 声呐舵机：`SetAngle(0..180)`；安全帧强制 90°；主机 `Sonar.SetServoAngle` 仅在允许调参时执行 | `TestApplySafety`、`TestActuatorActionsWhileDisarmed` |
| FR-ACT-06 | 两车都做舵机写入缓存：与上次相同的脉宽/角度跳过 I2C，减少总线占用。AkeMan 缓存 ch0/ch1；Arcade 缓存 ch1 声呐。Arcade 在 `!Armed 或 Link` 下的主机 `Sonar.SetServoAngle` 写成持久覆盖，后续拍继续生效，直到模式切换、非 Link 重新 arm、Stop/急停时清除；Link 下控制帧 `SonarAngle=-1` 表示保持不动 | 代码审查（`firmware/internal/apprun/peripherals.go` 与 `runtime.go` 的 `setSteering`/`SonarServo`/`ApplyDrive`） |
| FR-ACT-07 | Arcade 不写 ch0；`comm` 对 `Steering.*` 与 `IMU.ResetYaw` 先做车型能力检查并返回 `UNSUPPORTED`；`ApplyAction` 只处理 SonarAngle，Steering/ResetYaw 即使到达也无动作 | `TestSteeringUnsupportedWithoutServo`、`TestIMUResetUnsupportedWithoutIMU`；代码审查 |
| FR-ACT-08 | 主机舵机定位在 `!Armed 或 Link` 期间作为持久覆盖，直到 disarm→arm（非 Link）、Stop、切模式时清除；清除后由控制帧重新接管。AkeMan 覆盖 ch0+ch1；Arcade 仅 ch1 声呐（无 ch0/IMU）。SELECT 经 `FlagStopped`、主机 Stop 经 `Batch.Stop` 都会清覆盖 | 代码审查；`TestBatchStopFlag`；实车 |

### 6.8 FR-DISP：OLED 显示

| ID | 需求 | 验证 |
|----|------|------|
| FR-DISP-01 | 128×64 单色，SSD1306 页布局：8 页 ×128B；`page*128+x`，bit `y&7`；显存 1024B | `TestPageLayout`、`TestPageSlices` |
| FR-DISP-02 | 每 250ms 全屏重绘；整帧 `0x40+1024B`，50ms 最小刷新间隔；DMA 忙时丢帧 | 代码审查；实车 |
| FR-DISP-03 | 生产路径使用 SSD1306 水平寻址整帧 DMA（DMA1_Channel6/I2C1_TX），不可用/超时回退阻塞；DMA 在途时其他 I2C 事务先查 `Busy()`；`ui.Draw` 只写 framebuffer | `TestFlushFullFrame`、`TestDeviceSizeBudget`；代码审查 |
| FR-DISP-04 | 整帧发送失败保留 dirty，下周期重试；连续 5 次失败置 `displayOK=false`，不再刷屏但主环继续；DMA 启动/收尾失败不得永久阻塞 | 代码审查；实车 |
| FR-DISP-05 | AkeMan 8 行：模式/armed、距离/IR/yaw、油门/转向、level/循迹、误差/原始、编码器、避障相位/PS2/IMU/Link、版本/原因；Arcade 8 行为对应简化内容 | `firmware/internal/apprun/oled_ui.go`；实车 |
| FR-DISP-06 | 文本只用 `pkg/textfmt.Itoa`，支持负数；不使用 `strconv`/`fmt` | `grep`；`TestItoa`；`TestShowLineGlyph` |

### 6.9 FR-COMM：协议与命令处理

| ID | 需求 | 验证 |
|----|------|------|
| FR-COMM-01 | 帧格式/CRC/尾字节按 IF-UART-02；`Encode` 写调用方固定数组，容量不足返回 0；`NewFrame` 截断 >32B payload | `TestEncodeGoldenPing`、`TestEncodeTooSmall`、`TestMaxFrameSize`、`TestNewFrameCopiesPayload` |
| FR-COMM-02 | 解码器逐字节状态机；VER 不符、LEN>32、CRC 错、TAIL 错均重同步到 `AA 55`；截断/噪声不得 panic；坏帧直接丢弃，不产生 BAD_FRAME 响应（该结果码预留给未来显式校验） | `TestDecoderBadCRCResync`、`TestDecoderTruncatedFrameDoesNotEmit`、`TestDecoderNeverPanicsOnArbitraryBytes` |
| FR-COMM-03 | 响应首字节结果码：0 OK、1 BAD_FRAME、2 UNKNOWN_CMD、3 BAD_PARAM、4 BUSY、5 NOT_ARMED、6 UNSUPPORTED；响应回填 DEV/CMD/SEQ | `TestReplyEchoesRequest`、`TestUnknownCommands`、`TestBadPayloadLengthsAndValues` |
| FR-COMM-04 | 权限表：只读/急停总接受；调参仅 `!Armed 或 Link`；驱动仅 Link+armed；`SetReady(true)` 仅 Link；非 Link `SetMode` 仅 disarmed；Auto/Link 受 Allow 配置限制；`System.Reset` 不支持。车型能力检查先于权限/武装（FR-COMM-12）。被拒绝的请求不改变 `control.State` | `TestHostAllowsTable`、`TestDriveOnlyInLink`、`TestPIDTuningWhileArmedRejected`、`TestSetModeRequiresDisarmOutsideLink` |
| FR-COMM-05 | Mailbox：8 槽 SPSC，`head/tail` 原子；满时丢新帧并置 overflow；零值可用；不阻塞 | `TestMailboxFIFOAndOverflow`、`TestMailboxConcurrentSPSC`、`TestMailboxClearOverflow` |
| FR-COMM-06 | 主环每 10ms 最多 drain 4 帧；每批最多 4 应答/4 动作；应答只在主环写 | `TestBatchCapsAtFourFrames`；代码审查 |
| FR-COMM-07 | 命令只修改 `control.State` 或产生 `Action`；应用层在 `ApplyDrive` 后执行动作；SetPID/SetLevel 立即生效并附 Action；不分配 | `TestHandleBatchDoesNotAllocate`、`TestActuatorActionsWhileDisarmed` |
| FR-COMM-08 | `System.GetStatus` 返回 `[result,mode,armed,level,flags]`；flags bit0 armed、bit1 PS2、bit2 avoiding、bit4 `HasIMU`（能力位，host `status` 显示 `imu_cap`；遥测 bit4 才是 IMU 健康 `imu`）、bit5 line、bit6 Link、bit7 failsafe；bit3（obstacle）恒 0，障碍位只在遥测。`Line.Active` 每 tick 按输入刷新（与模式无关）；Link 中 `PS2OK` 每 tick 按最近读取刷新 | `TestStatusReply`、`TestStatusIMUBit`、`TestLineActiveTracksInputInAllModes` |
| FR-COMM-09 | `System.SetTelemetry(0/1)` 开/关遥测；其他值 BAD_PARAM；命令不写入 Flash | `TestSetTelemetry` |
| FR-COMM-10 | `SetPID` 载荷为 3×int16 大端（增益×1000），每项必须在 `0..10000`，越界 `BAD_PARAM` 且不修改 PID；`SetLevel` 为 u8，超过 MaxLevel 钳位；长度不足 `BAD_PARAM` | `TestPIDTuningWhileDisarmed`、`TestPIDGainRangeValidation`、`TestLevelClampAndAction`、`TestBadPayloadLengthsAndValues` |
| FR-COMM-11 | 同批 Stop/模式/arm 转换必须清除本批更早接受的 Drive/Wheel，防止 pre-stop 驱动在重新 arm 后残留 | `TestStopClearsEarlierDriveInSameBatch`、`TestModeAndArmTransitionsClearEarlierDriveInSameBatch` |
| FR-COMM-12 | 车型能力检查先于权限/武装：载荷长度合法时，Arcade（`HasSteeringServo=false`）的 `Steering.SetAngle/SetPulse/Center`、Arcade（`HasIMU=false`）的 `IMU.ResetYaw` 返回 `UNSUPPORTED`，不得回 `OK` 假成功；`SetPulse` 线上 µs 夹到标定舵机范围 | `TestSteeringUnsupportedWithoutServo`、`TestIMUResetUnsupportedWithoutIMU`、`TestSteeringPulseClampsToServoRange` |
| FR-COMM-13 | **Stop 赢过整批（stop-wins）**：一批中只要含被接受的 `System.Stop`/`Chassis.Stop`，本批所有动作全部丢弃（包括 Stop 之后到达帧追加的动作）；重复 Stop/重复 SELECT（无状态迁移）同样跳过动作批；本拍任一方向的 arm/模式变化也丢弃整批动作——`prevArmed/prevMode` 在 `comm.HandleBatch` 之前捕获，因此同拍 host `SetMode/SetReady` 与 PS2 状态变化都计入；应用层置 `SuppressStart`，同拍非 Link 的 PS2 START 不得重新武装。保证 `[SteeringAngle, Stop]` 任何顺序都不会在安全中位后移动舵机 | `TestStopClearsEarlierActions`、`TestActionAfterStopDiscarded`、`TestModeAndArmTransitionsClearEarlierActions`、`TestBatchStopFlag`、`TestSuppressStartKeepsDisarmed` |
| FR-COMM-14 | 速度环命令 `Chassis.SetSpeedPID(0x05)`（3×i16，增益 ×1000，0..10000）、`SetClosedLoop(0x06)`（u8 0/1）、`SetMaxPulses(0x07)`（2×u16，>0）；权限 PermTune（未武装或 Link），非 Link armed 返回 `BUSY`；直接修改 `State.Speed`，不产生硬件 Action；长度/取值非法 `BAD_PARAM` 且不改状态 | `TestSpeedLoopTuningCommands`、`TestSpeedLoopTuningRequiresPermTune`、`TestSpeedLoopTuningAllowedInLinkArmed`、`TestSpeedLoopBadParams` |

### 6.10 FR-TELE：遥测

| ID | 需求 | 验证 |
|----|------|------|
| FR-TELE-01 | 遥测为 EVT `System.Telemetry`，16B 载荷：mode u8、flags u8、throttle i8、turn i8、distance u16 mm、IR mask u16、line mask u16（bit0-4）、yaw i16（0.01°）、encL i16、encR i16（counts/s，饱和） | `TestTelemetryGoldenLayout`、`TestTelemetryRoundTrip` |
| FR-TELE-02 | 默认 100ms 发送一次；两车默认开启；`TelemetryEnabled=false` 时停发；seq 每帧自增 | `TestSetTelemetry`；代码审查 |
| FR-TELE-03 | flags：bit0 armed、bit1 PS2、bit2 avoiding、bit3 obstacle、bit4 IMU（仅可信）、bit5 line active、bit6 Link、bit7 failsafe | `SendTelemetry`；实车 |
| FR-TELE-04 | 距离无效（未就绪/超窗）编码 0xFFFF；有效距离 0..65535；编码器每 **50ms** 增量换算 counts/s（×20）并饱和 int16；遥测读速度环缓存，不重复 `Get()` | 代码审查；`TestDecodeTelemetryRejectsWrongLength` |
| FR-TELE-05 | 遥测只在主环 `uart.Write`；协议编码使用固定数组；顺序号用于丢帧检测 | 代码审查；实车抓包 |

### 6.11 FR-CFG：配置与参数

| ID | 需求 | 验证 |
|----|------|------|
| FR-CFG-01 | 每车参数集中在 `firmware/<car>/config.go` 的 `control.Config`；控制包不猜默认值 | 代码审查 |
| FR-CFG-02 | 参数默认值按 §9 表；实车不得通过改控制符号“修方向”，只能改 `LineOrder`/`YawSign`/`TrimNs`/PID/阈值 | 代码审查；`verification.md` |
| FR-CFG-03 | 两车差异必须由配置表达：`DefaultMode`、`Chassis`、`AllowAuto`、`HasSteeringServo`、`HasIMU`、`Servo`、PID | `config.go`；构建 |
| FR-CFG-04 | Level：0..90，步进 10；Triangle +10、Cross -10、R2 归零（R1 与 Square 切 AutoAvoid）；上电 level=0；START 不改变 level | `TestLevelButtons`；实车 |
| FR-CFG-05 | PID 增益在 wire 与代码中均按 ×1000 约定；`SetPID` 同时 Reset 历史 | `TestSetPIDResets`、`TestPIDTuningWhileDisarmed` |
| FR-CFG-06 | 命令/模式/level/PID/舵机位置均不写 Flash；上电回到默认值 | 代码审查；实车重启 |
| FR-CFG-07 | 中位 trim、循迹顺序、MPU 符号为标定项，必须有默认值且可实车调整 | `config.go`；实车 |
| FR-CFG-08 | 采样周期为编译期常量（PS2 5 ticks；AkeMan IR 5、MPU 2；编码器 5；遥测 100ms；重绘 250ms；整帧刷新 50ms）；不得运行时漂移 | `config.go`；代码审查 |
| FR-CFG-09 | `MaxLevel=90` 是硬上限；任何按键/主机 level 都不得超过；`SteeringGainPct=100` 默认 | `TestLevelClampAndAction`；`stepLevel` |

### 6.12 FR-HOST：上位机、蓝牙与示例

| ID | 需求 | 验证 |
|----|------|------|
| FR-HOST-01 | canonical 上位机为 `host/desktop`；协议常量必须与固件一致：`SetReady=0x11`、`SetTelemetry=0x12`、Steering 单字节、Status 5B、遥测 counts/s；`--self-test` 覆盖金帧与命令编号 | `desktop/test_protocol.py`、`main.py --self-test` |
| FR-HOST-02 | UART 驾驶必须显式 Link+Armed，每 150ms 续期；收到 `NOT_ARMED`、遥测离开 Link、断线或急停时自动退出并发送 Stop | `app.py` 代码审查；实车链路待验证 |
| FR-HOST-03 | 调参/舵机/遥测开关只影响当前开机周期；日志/CSV/曲线不写 Flash；不覆盖 PS2 优先权 | `app.py`；实车待验证 |
| FR-HOST-04 | 蓝牙工具 `host/bluetooth/btctl.py` 提供 ports/doctor/at-scan/at-console/configure/bind/unbind/link-test；配置/绑定默认 dry-run，`--apply` 才写；link-test 只发 Ping | `test_btctl.py`、`btctl.py --self-test`；真实 HC-05 待验证 |
| FR-HOST-05 | `firmware/examples` 至少提供 OLED/PS2/TB6612/超声/循迹/MPU/舵机/编码器 8 个可 `tinygo flash` 的示例，且不参与两车生产构建 | `scripts/build-examples.sh`；实机逐项待验证 |
| FR-HOST-06 | Python 测试覆盖 `host/desktop`、`host/bluetooth` 与 `vision/sim`（旧 `host/gui` 已归档至 `legacy/host/`） | `unittest`（最新计次见 `verification.md`） |

## 7. 非功能需求（NFR）

### 7.1 NFR-TIM：时序与实时性

| ID | 需求 | 验证 |
|----|------|------|
| NFR-TIM-01 | 控制节拍固定 10ms；循迹每拍更新；主环不得因显示/日志阻塞控制决策 | 代码审查；实车 10 分钟 |
| NFR-TIM-02 | 周期：PS2/超声/IR 50ms、MPU 20ms、编码器+速度环 50ms、遥测 100ms、OLED 重绘 250ms、整帧刷新 ≥50ms | 代码常量；示波器/日志 |
| NFR-TIM-03 | 控制先于显示；整帧 DMA 启动在控制/执行/通信之后；若某拍超时，后续 tick 合并/跳过，不补跑 | 代码审查；两车 `Sleep` 网格 |
| NFR-TIM-04 | PS2 主路径单次快速读 ≤5ms，不 reconfig；reconfig 只在 `Armed=false` 时、≤1 次/秒 | `ReadGamepadFast`；实车计时 |
| NFR-TIM-05 | 每拍最多 drain 4 条 UART 命令，避免命令风暴饿死控制 | `main.go`；`TestBatchCapsAtFourFrames` |
| NFR-TIM-06 | I2C 事务有界：OLED 整帧 `0x40+1024B`（DMA 约 23ms@400k，非阻塞；回退阻塞同长）、PCA 4B、MPU 14B；DMA 在途时其他事务跳过 | 代码审查；实车 A1/A10 |
| NFR-TIM-07 | 最坏单拍预算目标 ≤10ms：PS2 ≤5ms + MPU ≤1.5ms 在控制前；OLED DMA 启动不阻塞，回退阻塞在控制之后 | 实车/示波器；OI-18 |

### 7.2 NFR-RES：资源

| ID | 需求 | 验证 |
|----|------|------|
| NFR-RES-01 | 两车 Flash ≤63,000B、RAM ≤12KB（12,288B） | `tinygo build -size short` |
| NFR-RES-02 | 2026-11-23 TB6612/速度环/DMA 后实测：AkeMan 37,940/4,312（Flash 余量 25,060）；Arcade 34,420/4,312（余量 28,580）；`-size short` 不含 OLED 堆约 2.1KB，实际 RAM ≈6.4KB；两车均用 `Sleep` 网格 | `implementation.md` §1.3；构建日志 |
| NFR-RES-03 | 控制/协议/显示热路径禁止堆分配（`make/new/append` 扩容/字符串拼接）；固定数组 | `TestHotPathDoesNotAllocate`、`TestHandleBatchDoesNotAllocate`、`TestPageNoAlloc`、`TestAppendItoaDoesNotAllocate`、`TestShowLineBytesNoAlloc` |
| NFR-RES-04 | 遥测/协议/显示缓冲为固定大小；mailbox 8 帧；无动态内存 | 代码审查 |

### 7.3 NFR-REL：可靠性与故障隔离

| ID | 需求 | 验证 |
|----|------|------|
| NFR-REL-01 | 安全状态机每拍运行且结果确定；同一输入序列产生同一输出 | host 测试；代码审查 |
| NFR-REL-02 | 任一 I2C 器件缺失/失败不得阻塞主环：OLED 5 次失败停用；MPU 失败 `IMUOK=false`；PCA 写失败只影响舵机 | 实车拔件；代码审查 |
| NFR-REL-03 | 单一硬件所有者：I2C/UART 写只在主环；RX goroutine 只入队；禁止跨 goroutine 碰外设 | 代码审查；`grep` |
| NFR-REL-04 | PS2 重配置只在 disarmed；armed 时不得出现长阻塞 | `servicePS2Recovery`、`ReadGamepadFast` |
| NFR-REL-05 | 显示是低优先级调试功能，不得影响控制；显示失败可整块关闭 | `ServiceDisplay` |
| NFR-REL-06 | 连续运行 10 分钟不得复位/死机/I2C 挂死/PS2 掉线不恢复（目标；当前未实车验证） | 实车清单；OI-15 无看门狗 |
| NFR-REL-07 | 协议坏帧/噪声不得改变控制状态；只有完整合法帧才入 mailbox | `TestDecoderNeverPanicsOnArbitraryBytes`、`TestDecoderNoiseDoesNotEmit` |

### 7.4 NFR-MAINT：可维护性

| ID | 需求 | 验证 |
|----|------|------|
| NFR-MAINT-01 | 依赖规则：`control`/`comm`/`protocol`/`textfmt` 不导入 `machine`/`time`/驱动；驱动不导入 `firmware/{akeman,arcade}`；`host` 不导入 `firmware` | 代码审查；`go list`/`grep` |
| NFR-MAINT-02 | 纯逻辑可在 host `go test`；时间以 `nowMs int64` 注入；算法与硬件解耦 | `go test` 纯包 |
| NFR-MAINT-03 | 两车不复制控制算法；共享放 `internal/control`，车特异放各自 `config/main/hardware/ui`；禁止合并两车 `Update` 算法 | 代码审查 |
| NFR-MAINT-04 | `gofmt -l firmware pkg host` 无任何输出（旧 `pkg/oleddma` 已归档，例外消除） | CI/手动；P2-18 |
| NFR-MAINT-05 | 代码、协议、引脚、默认值变化必须同步 canonical docs；需求 ID 不复用 | 代码评审 |
| NFR-MAINT-06 | `legacy/` 不被生产导入；`pkg/` 只含 `protocol`/`textfmt`；归档代码不保证可编译 | `grep`；2026-11-22 Task 21 核对 |

### 7.5 NFR-TEST：测试与验证

| ID | 需求 | 验证 |
|----|------|------|
| NFR-TEST-01 | 纯包测试命令通过：`go test ./firmware/control ./firmware/comm ./pkg/protocol ./pkg/textfmt` | 2026-11-23 通过 |
| NFR-TEST-02 | 驱动/传输测试通过：`motor`（方向/Duty）、`servo`、`mpu6050`、`ps2`、`sonar`、`line`、`i2cbus`、`pkg/transport`、`pkg/relay` | 见 `verification.md` |
| NFR-TEST-03 | 四车 TinyGo 构建通过；`edge/agent`、`host/ioctl`、`host/gamepad`、`vision/follow/cmd/simstep` 构建通过；Go + Python 单测与 `gen-protocol.py --check` 通过；外设示例构建通过 | 见 `verification.md` |
| NFR-TEST-04 | 协议 golden、CRC、遥测布局、坏帧重同步、mailbox 并发必须有测试 | `pkg/protocol/*_test.go` |
| NFR-TEST-05 | 安全/模式/循迹/避障/权限必须有 host 测试；新增行为先写失败测试 | 测试列表见 §11 |
| NFR-TEST-06 | 实车清单逐项记录通过/失败/现象/后续；未通过项不得删除 | `verification.md`；当前未实车 |

## 8. 状态机

### 8.1 顶层模式状态机

状态：`Manual`、`Line`、`Auto`（仅 AkeMan）、`Link`。模式切换有两条入口，行为不同：PS2 按键/控制层兜底走 `control.SetMode`（会回退 Manual）；主机请求走 `comm` 校验（拒绝且**不改变状态**）。

**A. PS2 按键与控制层（`control.SetMode`）**

| 当前 | 事件 | 守卫 | 新状态 | 动作 |
|------|------|------|--------|------|
| 上电 | — | — | `DefaultMode`（AkeMan Manual / Arcade Line） | disarmed，level=0，PID/line/avoid 复位 |
| 任意非 Link | L1 | — | Manual | disarm、PID/line/avoid 复位、舵机回中 |
| 任意非 Link | L2 | — | Line | 同上 |
| 任意非 Link | R1 / Square | `AllowAuto=true` | Auto | 同上 |
| 任意非 Link | R1 / Square | `AllowAuto=false` | 原模式 | 忽略（Arcade 无 Auto） |
| Link | L1 / L2 | — | Manual / Line | 退出 Link、disarm、复位 |
| Link | R1 / Square | `AllowAuto=true` | Auto | 退出 Link、disarm、复位 |
| Link | R1 / Square | `AllowAuto=false` | Link | 忽略（防误触退出 Offboard） |
| Link | 500ms 无驱动 | — | Manual | disarm、LinkLost、PID/line/avoid 复位 |
| 任意 | SELECT | — | 原模式（Link→Manual） | `Stop`（disarm、Disarmed）；Link 中退出 |
| Link | START | — | Link | 忽略 |
| 任意非 Link | START（`Armed=false`） | — | 原模式 | Armed=true，清全部锁存/Reason |
| 任意非 Link | START（`Armed=true`） | — | 原模式 | Armed=false；不清 Failsafe/Reason |
| 任意（控制层兜底） | `control.SetMode` 非法（>3）/不支持 | — | Manual | disarm、PID/line/avoid 复位；非法模式号锁存 `FailsafeModeChange`（保留/仅控制 API 路径可达：生产 host `SetMode` 对 >3 回 `BAD_PARAM`，PS2 只发合法模式），合法但不支持的模式不额外锁存 |

`control.SetMode` 是唯一的“回退 Manual”路径，只在按键处理和控制层未知模式兜底时被调用；主机请求不会走到回退（见 B）。因此 `FailsafeModeChange` 是保留的控制 API/测试兜底，不是正常生产回退路径。

**B. 主机 `System.SetMode`（`comm.Handler` 校验）**

| 当前 | 请求 | 结果码 | 状态变化 |
|------|------|--------|----------|
| 任意 | `SetMode(>Link)` | `BAD_PARAM` | 无 |
| 任意 | `SetMode(Auto)` 且 `AllowAuto=false` | `UNSUPPORTED` | 无 |
| 任意 | `SetMode(Link)` 且 `AllowLink=false` | `UNSUPPORTED` | 无 |
| 非 Link、`Armed=true` | `SetMode(Manual/Line)` 或 `SetMode(Auto)`（`AllowAuto=true`） | `BUSY` | 无 |
| 非 Link、`Armed=false` | `SetMode(Manual/Line)` 或 `SetMode(Auto)`（`AllowAuto=true`） | `OK` | 对应模式，disarm、复位 |
| Link、任意 Armed | `SetMode(Manual/Line)` 或 `SetMode(Auto)`（`AllowAuto=true`） | `OK` | 退出 Link、disarm、复位 |
| 任意 | `SetMode(Link)` | `OK` | Link、disarm、只清 PS2Lost（其他锁存保留）、记录 LinkStartMs |

主机校验顺序为：长度 → 非法值 → `AllowAuto`/`AllowLink` → 非 Link armed 的 BUSY；因此不支持的模式在 armed 时仍返回 `UNSUPPORTED` 而非 `BUSY`。

### 8.2 安全状态机

安全状态由 `Armed`/`Failsafe` 两个标志派生（代码中没有独立枚举），按以下优先级判定：

| 状态 | 条件 | 执行器 | 说明 |
|------|------|--------|------|
| `FAILSAFE` | `Failsafe=true`（无论 `Armed`） | 强制 0 / 中位 | 锁存原因见 `Reason` |
| `READY` | `Failsafe=false` 且 `Armed=true` | 输出控制帧 | 可行驶 |
| `DISARMED` | `Failsafe=false` 且 `Armed=false` | 强制 0 / 中位 | 正常待命 |

`FAILSAFE` 优先于 `READY`：`StopOnLinkLoss=false` 时 `PS2Lost` 可以锁存而 `Armed` 仍为 true，此时状态是 `FAILSAFE` 而不是 `READY`。OLED 仍只显示 `ARMED`/`DISARMED`（`armedName`），failsafe 由原因行与遥测 bit7 表达。

| 当前 | 事件 | 守卫/动作 | 新状态 |
|------|------|-----------|--------|
| 上电 | — | Armed=false, Failsafe=false, Reason=None；PWM=0、方向低 | DISARMED |
| DISARMED | START（非 Link） | Armed=true，清 Failsafe/Reason | READY |
| DISARMED | `SetReady(true)`（Link） | Armed=true，清全部锁存/Reason，HostOK=true，刷新 grace | READY |
| READY | START（非 Link） | Armed=false；不触碰 Failsafe/Reason | DISARMED |
| READY | `SetReady(false)`（Link） | Armed=false；不清 Failsafe/Reason | DISARMED |
| READY | SELECT / `System.Stop` / `Chassis.Stop` | Armed=false，Failsafe=true，Reason=Disarmed；Link 中保持 Link 并重启 grace | FAILSAFE |
| READY | 非 Link 连续 3 次 PS2 失败 | Failsafe=true，Reason=PS2Lost；`StopOnLinkLoss=true`（默认）时 Armed=false，否则保持 Armed=true | FAILSAFE |
| READY | Link 500ms 无驱动 | Failsafe=true，Reason=LinkLost，Armed=false，Mode=Manual，复位 PID/line/avoid | FAILSAFE |
| FAILSAFE | 成功 PS2 读取，`Reason==PS2Lost` | 只清 PS2Lost/Failsafe；不改变 Armed | Armed=false → DISARMED；Armed=true（`StopOnLinkLoss=false`）→ READY |
| FAILSAFE | 成功 PS2 读取，`Reason!=PS2Lost` | 原因保持 | FAILSAFE |
| FAILSAFE（Armed=false） | START（非 Link） | Armed=true，清全部锁存/Reason | READY |
| FAILSAFE（Armed=true） | START（非 Link） | Armed=false；不清 Failsafe/Reason | FAILSAFE（需再按一次 START） |
| FAILSAFE | `SetReady(true)`（Link） | Armed=true，清全部锁存/Reason，刷新 grace | READY |
| FAILSAFE | `SetReady(false)` | 只清 Armed；Failsafe/Reason 保持 | FAILSAFE |
| FAILSAFE | SELECT / Stop | Armed=false，Reason 覆盖为 Disarmed（仍锁存） | FAILSAFE |
| DISARMED | SELECT / Stop | Armed=false，Failsafe=true，Reason=Disarmed | FAILSAFE |
| 任意 | 模式切换（`control.SetMode`） | Armed=false；进入 Link 只清 PS2Lost；非法模式号（>3）锁存 ModeChange；退出 Link 或其它切换不清 | 进入 Link → 保留已有锁存；否则按锁存 → FAILSAFE/DISARMED |

### 8.3 避障 FSM（仅 AkeMan Auto）

| 相位 | 进入动作 | 输出 | 转移条件 |
|------|----------|------|----------|
| Idle | 清扫描记忆 | 油门=level，左右轮=level，声呐 90° | `SonarValid && dist<350` 或 IR 左/右 → Stopping；`!Armed` → Idle 输出 0 |
| Stopping | PhaseStart=now | 不动，声呐 90° | 100ms → ScanSet(index=0) |
| ScanSet | 命令扫描角 | 不动，声呐=`angles[index]` | 下一拍 → ScanSettle（PhaseStart=now） |
| ScanSettle | 保持角度 | 不动，声呐=当前角 | 250ms → 采样 `Dists[index]`（无效=999）→ ScanSample |
| ScanSample | — | 不动，声呐=下一角或 90° | index<4 → ScanSet；否则 → Choose |
| Choose | IR 融合、选最大、45° 优先、全阻塞 180° | 不动，声呐 90° | 立即 → Turn（记录 StartYaw/Target/Timeout） |
| Turn | 按 Tank/Arc 输出 | Tank：±50 反向轮、舵机中位；Arc：Ackermann(60,±100) | 偏航达标或超时（2.5/3/4s）→ Cooldown |
| Cooldown | PhaseStart=now | 不动，声呐 90° | 300ms → Idle |
| 任意 | `!Armed` | 复位 Idle，输出 0，声呐 90° | 立即 |

### 8.4 Link 状态机

状态：`NotLink`、`LinkDisarmed`、`LinkArmed`。

| 当前 | 事件 | 动作 | 新状态 |
|------|------|------|--------|
| NotLink | 主机 `SetMode(Link)`（AllowLink） | 只清 PS2Lost（其他锁存保留），LinkStartMs=now，Armed=false | LinkDisarmed |
| LinkDisarmed | `SetReady(true)` | Armed=true，清全部锁存，HostOK=true，刷新 grace | LinkArmed |
| LinkArmed | `SetReady(false)` | Armed=false；Failsafe/Reason 不变；保持 Link | LinkDisarmed（无锁存）/FAILSAFE（有锁存） |
| LinkArmed | 主机 `Stop` | Armed=false，Failsafe=true，Reason=Disarmed，重启 grace；保持 Link | FAILSAFE（Link 保持） |
| LinkArmed | Drive/Wheel（Link 且 armed） | 更新 HostInput，刷新 LastDriveMs | LinkArmed |
| 任意 Link | PS2 L1/L2/R1(Square)（受车型能力约束） | 退出 Link + disarm | NotLink（对应模式） |
| 任意 Link | PS2 SELECT | Stop + 退出 Manual | NotLink |
| 任意 Link | 超过 `LinkTimeoutMs` 无驱动（默认 500ms，≤0 仍 500ms） | 停车、disarm、LinkLost | NotLink（Manual） |
| 任意 Link | 主机 `SetMode(0/1/2)` | 退出 Link + disarm | NotLink（对应模式） |

`LinkDisarmed`/`LinkArmed` 是链路子状态，与 §8.2 的安全状态正交：`Stop` 后 Link 保持但安全状态是 `FAILSAFE`；`SetReady(false)` 只清 `Armed`，若已有锁存则仍为 `FAILSAFE`。进入 Link 只清 `PS2Lost`；`SetReady(true)` 清全部锁存；退出 Link 不会清锁存。

### 8.5 主机命令权限矩阵

| 命令 | 非 Link、disarmed | 非 Link、armed | Link、disarmed | Link、armed |
|------|-------------------|----------------|----------------|-------------|
| `System.Stop`、`Chassis.Stop` | OK（停车 disarm） | OK（停车 disarm） | OK（停车 disarm，仍 Link） | OK（停车 disarm，仍 Link） |
| `Ping`、`GetStatus`、`SetTelemetry`、`Sonar.Read`、`Line.Read`、`IMU.ReadYaw` | OK | OK | OK | OK |
| `SetPID`、`SetLevel` | OK | BUSY | OK | OK |
| `Steering.*`、`Sonar.SetServo`、`IMU.ResetYaw` | OK | BUSY | OK | OK |
| `SetReady(true)` | NOT_ARMED | NOT_ARMED | OK（arm） | OK |
| `SetReady(false)` | OK | OK | OK | OK |
| `SetMode(0/1/2)` | OK | BUSY | OK（退出 Link） | OK（退出 Link） |
| `SetMode(Link)` | OK（需 AllowLink） | OK（需 AllowLink，进入即 disarm） | OK（重置 Link grace） | OK（重置 Link grace，disarm） |
| `SetMode(Auto)` | 需 AllowAuto | 需 AllowAuto + BUSY | 需 AllowAuto + 退出 Link | 需 AllowAuto + 退出 Link |
| `Chassis.SetDrive/SetWheel` | UNSUPPORTED | UNSUPPORTED | NOT_ARMED | OK（500ms 超时） |
| `System.Reset` | UNSUPPORTED | UNSUPPORTED | UNSUPPORTED | UNSUPPORTED |
| 未知 DEV/CMD | UNKNOWN_CMD | UNKNOWN_CMD | UNKNOWN_CMD | UNKNOWN_CMD |
| 长度/参数非法 | BAD_PARAM | BAD_PARAM | BAD_PARAM | BAD_PARAM |

表中的 `BUSY`/`NOT_ARMED`/`UNSUPPORTED`/`BAD_PARAM` 均不改变 `control.State`；被拒绝的 Drive/Wheel 仍刷新 Link 保活时间戳但不产生驱动。心跳只由 Drive/Wheel、`SetMode(Link)`、`SetReady(true)` 刷新，Ping/Status/调参帧不保活；因此 host 进入 Link 后需在 500ms 内 arm（GUI Link+Arm 一键）。Arcade 的 `Steering.*` 与 `IMU.ResetYaw` 因车型能力返回 `UNSUPPORTED`（先于权限/武装检查）；PID 增益越界为 `BAD_PARAM`。只有 `control.SetMode`（按键/控制层兜底，非主机路径）会回退 Manual。

## 9. 配置默认值

### 9.1 `control.Config`（`firmware/<car>/config.go`）

| 配置 | AkeMan | Arcade | 说明 |
|------|--------|--------|------|
| `DefaultMode` | `Manual` | `Line` | 上电模式 |
| `Chassis` | `Ackermann` | `Arcade` | 混控 |
| `AllowAuto` | `true` | `false` | Arcade 无 Auto |
| `AllowLink` | `true` | `true` | Link 可用 |
| `HasSteeringServo` | `true` | `false` | ch0 |
| `HasIMU` | `true` | `false` | MPU6050 |
| `MaxLevel` | `90` | `90` | 速度上限 |
| `SteeringGainPct` | `100` | `100` | 手动转向增益 |
| `Servo.MinPulseNs` | `1_166_666` | 0（未用） | 1.166ms |
| `Servo.MidPulseNs` | `1_500_000` | 0（未用） | 1.5ms |
| `Servo.MaxPulseNs` | `1_833_333` | 0（未用） | 1.833ms |
| `Servo.TrimNs` | `50_000` | 0（未用） | +50µs 中位 |
| `IRThrottleLimit` | `30` | `30` | AkeMan 有效；Arcade 无 IR |
| `ObstacleDistThresholdMM` | `350` | `350` | 避障/遥测阈值（Arcade 无 Auto，仅遥测 flag） |
| `SonarValidWindowMs` | `150` | `150` | 3×50ms |
| `ScanSettleMs` | `250` | 0（未用） | 每角等待 |
| `AvoidCooldownMs` | `300` | 0（未用） | 冷却 |
| `AvoidPrefer45HysteresisMM` | `100` | 0（未用） | 45° 优先 |
| `AvoidTurnMode` | `Tank` | 0（未用） | 可切 Arc |
| `TankTurnSpeedPct` | `50` | 0（未用） | 坦克转向 |
| `ArcTurnThrottlePct` | `60` | 0（未用） | 弧线转向 |
| `Turn45TimeoutMs` | `2_500` | 0（未用） | 45° |
| `Turn90TimeoutMs` | `3_000` | 0（未用） | 90° |
| `Turn180TimeoutMs` | `4_000` | 0（未用） | 180° |
| `TurnToleranceCentiDeg` | `500` | 0（未用） | 5° |
| `YawSign` | `1` | 0（未用） | 实车标定 |
| `LineKp` | `300` | `300` | ×1000 |
| `LineKi` | `0` | `0` | |
| `LineKd` | `800` | `0` | Arcade 无 D |
| `LineMaxIntegral` | `100_000` | `100_000` | 抗饱和 |
| `LineLostMs` | `200` | `200` | 丢线搜索窗 |
| `LostLinePolicy` | `SearchThenStop` | `SearchThenStop` | 可选 Continue/Stop |
| `LineOrder` | `Tracking1Leftmost` | `Tracking1Leftmost` | 实车可切 Rightmost |
| `Speed.Enabled` | `true` | `true` | 编码器闭环默认开启 |
| `Speed.MaxPulsesL/R` | `422/418` | `370/370` | 满速 50ms 脉冲数（Arcade/Follow 为初值，**必须实车标定**） |
| `Speed.EncoderSignL/R` | `1/1` | `1/1` | 方向修正 |
| `Speed.MinPWM` | `5` | `5` | 死区补偿 |
| `Speed.Kp/Ki/Kd` | `180/50/0` | `150/50/0` | ×1000（Follow 同 Arcade `150/50/0`） |
| `Speed.SlewLimit` | `25` | `30` | 每 50ms PWM 最大变化 |
| `Speed.StallPWM/Cycles` | `60/20` | `60/20` | 1s 无脉冲判堵转 |
| `StopOnLinkLoss` | `true` | `true` | PS2 失联 disarm |
| `LinkTimeoutMs` | `500` | `500` | 无驱动超时；≤0 仍回退 500ms，不会关闭 |

PID 默认值（均按 ×1000 约定）：循迹 AkeMan `300/0/800`，Arcade `300/0/0`，`LineMaxIntegral=100_000`。速度环 PID：AkeMan `180/50/0`（`MaxPulses 422/418`），Arcade/Follow `150/50/0`（`MaxPulses 370/370`，须实车标定）。

### 9.2 周期/通道/常量

| 常量 | AkeMan | Arcade | 说明 |
|------|--------|--------|------|
| 转向舵机通道 | ch0 | 无 | PCA9685 |
| 声呐舵机通道 | ch1 | ch1 | PCA9685 |
| `ps2ReadTicks` | 5 | 5 | 50ms |
| `irReadTicks` | 5 | — | 50ms |
| `sonarTriggerTicks` | 5 | 5 | 50ms |
| `mpuUpdateTicks` | 2 | — | 20ms |
| `encoderReadTicks` | 5 | 5 | 50ms：速度环 + counts/s |
| `ps2ReconfigIntervalMs` | 1000 | 1000 | ≤1 次/秒 |
| `ps2FailLimit` | 3 | 3（安全层） | 3 次失败≈150ms |
| `telemetryIntervalMs` | 100 | 100 | 遥测 |
| `drawIntervalMs` | 250 | 250 | OLED 重绘 |
| `flushIntervalMs` | 50 | 50 | 整帧最小刷新间隔 |
| `mpuCalibrateDelayMs` | 2000 | — | 启动校准 |
| `firmwareVersion` | `"v2.0"` | `"v2.0"` | UI |
| `NewState.Level` | 0 | 0 | 上电 |
| `NewState.TelemetryEnabled` | true | true | 默认开 |

## 10. 验收标准（AC）

| ID | 验收标准 | 状态 |
|----|----------|------|
| AC-01 | 两车 `tinygo build -target=bluepill -size short` 成功；Flash ≤63,000B、RAM ≤12KB | ✅ 2026-11-23：37,940/4,312、34,420/4,312（另 OLED 堆约 2.1KB） |
| AC-02 | `go test ./firmware/control ./firmware/comm ./pkg/... ./firmware/driver/... ./edge/... ./host/... ./vision/...` 全通过（含 `pkg/transport` 与 `-race`） | ✅ 见 `verification.md` |
| AC-03 | `edge/agent`、`host/ioctl`、`host/gamepad`、`vision/follow/cmd/simstep` 构建通过；`host/desktop`/`btctl` 自检与 Python 单测通过 | ✅ 见 `verification.md` |
| AC-04 | 两车不导入旧 `pkg/ioctrl`、`pkg/i2cbus`、`pkg/oleddma`、`pkg/display`、`pkg/device`、`sensor/*`、`legacy/*` | ✅ grep 无输出 |
| AC-05 | 所有**电机**写入经 `hw.ApplyDrive` 门（舵机定位另经 `ApplyAction`，不产生运动）；PS2 失联、Line、Auto、坦克转向、SELECT 场景均停车 | ✅ host 测试；实车待验证 |
| AC-06 | `-1` 速度、负 Itoa、IR 回高、循迹丢线方向、声呐 `-1` 覆盖均有代码修复或测试 | ✅ 代码/测试；IR 旧包已移出主路径 |
| AC-07 | 新协议帧/CRC/遥测在固件与 host CLI 互通；错误帧可重同步 | ✅ host 测试/golden；实车待验证 |
| AC-08 | 避障 FSM 无不可达状态；扫描约 1.1–1.2s；冷却/45° 优先/超时生效 | ✅ host 测试；实车待验证 |
| AC-09 | `docs/requirements.md` 可独立作为重新设计输入；`docs/analysis.md` 描述与当前代码一致 | ✅ 本次交付 |
| AC-10 | PS2 快速读 ≤5ms；拔出约 150ms 内停车 disarm；armed 时无 reconfig 长阻塞 | ⏳ 实车待验证 |
| AC-11 | Link 不依赖 PS2 可进入/驱动；权限表按 §8.5；Stop 始终急停；退出 Link disarm | ✅ host 测试；实车待验证 |
| AC-12 | `LineOrder` 可配；线放 Tracking1 下时 `LineError<0` 且向左修正；两种顺序有测试 | ✅ host 测试；实车标定待验证 |
| AC-13 | 最终根目录布局符合计划；`firmware/{akeman,arcade}` 构建路径生效；`pkg/` 只含 `protocol`、`textfmt`；`legacy/` 有 README | ✅ 2026-11-22 Task 21 |
| AC-14 | 两车遥测默认 100ms 开启；16B 布局/flags 与 host 一致 | ✅ 代码/测试；实车抓包待验证 |
| AC-15 | 舵机中位/端点、MPU YawSign、PID、阈值实车可调并记录，不以“改符号”修方向 | ⏳ 实车 |
| AC-16 | 连续运行 10 分钟无复位/I2C 挂死/PS2 不恢复 | ⏳ 实车 |
| AC-17 | `gofmt -l firmware pkg host` 无任何输出 | ✅ 2026-11-22 Task 21（无旧包例外） |
| AC-18 | `docs/README.md` 索引完整，新文档标为唯一真相；归档 README 有“历史/不再维护”横幅 | ✅ 本次交付 |
| AC-19 | 8 个外设示例均通过 `tinygo build -target=bluepill`；示例 README 给出接线/判据/安全警示 | ✅ 2026-11-23 构建；实机待验证 |

## 11. 追溯矩阵

> 代码路径为当前生产路径；测试名为 host 测试（`go test`）。实车项见 `verification.md`。

| 需求 | 代码路径 | 测试/证据 |
|------|----------|-----------|
| HR-MCU-01..03 | `firmware/board`、`firmware/app/*/config.go` | `tinygo build`；`board.go` |
| HR-PIN-01..09、IF-PIN-01..12 | `firmware/board/board.go` | 代码审查；实车接线 |
| HR-PWR-01..04 | 硬件接线；`hardware.md` | 实车；OI-08 |
| HR-SEN-01..06 | `driver/line`、`sonar`、`mpu6050`、`encoder`；`internal/apprun/peripherals.go` | 驱动测试；实车 |
| HR-ACT-01..05、IF-I2C-02..03、IF-PIN-01..02 | `driver/motor`、`servo`；`internal/apprun/peripherals.go` | 代码审查；实车 |
| HR-I2C-01..02、IF-I2C-01..05 | `internal/apprun/{i2c_stm32.go,peripherals.go,runtime.go}` | 代码审查；实车 |
| HR-UART-01、IF-UART-01..07 | `internal/apprun/{app.go,uart_tx_stm32.go}`、`pkg/protocol`、`pkg/transport` | `frame_test.go`、`mailbox_test.go`、host 构建 |
| HR-PS2-01..02、IF-PS2-01..04 | `driver/ps2`（`ButtonState`）、`internal/apprun/peripherals.go` | `button_state_test.go`；实车 |
| HR-SERVO-01、FR-ACT-03..05 | `driver/servo`、`control/actuator.go` | `servo_test.go`、`TestTurnPulseNs` |
| FR-BOOT-01..07 | `firmware/app/*/main.go`、`internal/apprun/{app.go,peripherals.go}` | 代码审查；实车启动 |
| FR-SAFE-01..13 | `control/safety.go`、`mode.go`、`internal/apprun/{peripherals.go,runtime.go}` | `safety_test.go`、`mode_test.go` |
| FR-MAN-01..07 | `control/manual.go`、`mode.go` | `TestManualLevelAndTurn`、`TestManualGainAndIRClamp`、`TestManualSonarAngleMapping` |
| FR-TRK-01..12 | `control/line.go`、`mode.go`；`driver/line` | `line_test.go`、`TestLine...` |
| FR-AUTO-01..15 | `control/avoid.go`、`mode.go`；`internal/apprun/peripherals.go` | `avoid_test.go`、`TestAuto...` |
| FR-LINK-01..09 | `control/link.go`、`safety.go`、`firmware/comm/{batch,system,chassis,actuators}.go` | `mode_test.go` Link 测试、`commander_test.go` |
| FR-ACT-01..08 | `driver/motor`、`driver/servo`、`internal/apprun/{peripherals.go,runtime.go}` | 代码审查；`servo_test.go` |
| FR-DISP-01..06 | `driver/oled`、`internal/apprun/{oled_ui.go,runtime.go}` | 板级 `examples/oled`；host 测 `i2cbus`；实车 |
| FR-COMM-01..14 | `pkg/protocol`、`firmware/comm/{batch,system,chassis,actuators}.go`、`internal/apprun/app.go` | `frame_test.go`、`commander_test.go`、`mailbox_test.go` |
| FR-TELE-01..05 | `pkg/protocol/telemetry.go`、`internal/apprun/runtime.go` | `TestTelemetryGoldenLayout`、`TestTelemetryRoundTrip` |
| FR-CFG-01..09 | `firmware/app/*/config.go`、`control/types.go` | 代码审查；`TestNewState`、`TestLevelButtons` |
| NFR-TIM-01..07 | `internal/apprun/{app.go,peripherals.go,runtime.go}`、`firmware/app/*/config.go` | 代码审查；实车 10 分钟 |
| NFR-RES-01..04 | 构建产物；`protocol`/`comm`/`fb` 固定数组 | 见 `verification.md` §3；`TestDeviceSizeBudget`、`TestHotPathDoesNotAllocate`、`TestHandleBatchDoesNotAllocate` |
| NFR-REL-01..07 | `safety.go`、`DisplayRunner`、`ReadGamepadFast`、`Decoder` | 测试；实车 |
| NFR-MAINT-01..06 | 目录/依赖；`gofmt`；`legacy` 隔离 | `grep`、`gofmt` |
| FR-HOST-01..06 | `host/desktop`、`host/bluetooth/btctl.py`、`firmware/examples` | desktop/btctl 自检、Python 38 项、示例构建 |
| NFR-TEST-01..06 | 测试命令；`verification.md` | 见 `verification.md`；实车待验证 |

## 12. 变更记录

| 版本 | 日期 | 变更 |
|------|------|------|
| 1.8 | 2026-11-24 | 扁平重构文档同步：`firmware/driver`（单数）、`sonar`/`line`、单一 DMA `oled`、`ButtonState` 嵌入 PS2（`Down`/`Pressed`/`Released`）；示例增补 `oled_demo`/`bluetooth`/`servo_ps2`；host 可测 218 Go + 33 Python；设计 As-built 回填 |
| 1.7 | 2026-11-23 | 上位机/工具/示例同步：新增 canonical `host/desktop`（按本仓库协议修正 SetReady/SetTelemetry 编号、Steering 单字节、Status 5B、遥测 counts/s）、`host/bluetooth/btctl.py`（AT 扫描/配置/rfcomm/Ping，默认 dry-run）、`firmware/examples` 8 个单外设实机示例；Python 测试 33 项，示例全部 TinyGo 构建通过 |
| 1.6 | 2026-11-23 | 能力迁移：电机 TB6612FNG（20kHz、STBY 可选、Stop/Brake）；编码器闭环速度环（50ms、前馈+增量 PID、斜率/死区/堵转，`FailsafeStall`）；OLED 水平寻址整帧 DMA（DMA1_Channel6/I2C1_TX、超时 abort、阻塞回退、共享 I2C 互斥）。新增 FR-COMM-14 与速度环配置/时序/验收；最终尺寸 AkeMan 37,940/4,312、Arcade 34,420/4,312（另 OLED 堆约 2.1KB）；测试 207 Go + 23 Python |
| 1.5 | 2026-11-23 | 文档终审（历史，资源数字已被 1.6 取代）：当时尺寸 AkeMan 34,936/4,312（余量 28,064）、Arcade 31,144/4,312（余量 31,856）；`prevArmed/prevMode` 在 `comm.HandleBatch` 前捕获，同拍 host `SetMode/SetReady` 与 PS2 状态变化也丢弃动作批；Stop 赢过整批；`FailsafeModeChange` 仅控制 API/测试非法模式（>3）可达；GUI Link 按钮为 Link+Arm 一键 |
| 1.4 | 2026-11-23 | **历史，资源数字已被 1.5 取代**：当时终审同步，尺寸 AkeMan 34,776/4,312（余量 28,224）、Arcade 31,240/4,312（余量 31,760）；新增 FR-COMM-13 stop-wins（同批 host Stop 丢弃全部动作，重复 Stop/SELECT 跳过动作批，`SuppressStart` 抑制同拍 START）；Arcade `ActionSonarAngle` 持久覆盖 + 写缓存；Arcade UI 线误差标签 `Trk:`；host Status flags bit4 渲染 `imu_cap`（能力）而遥测保留 `imu`（健康）；GUI Link+Arm 一键同发 `SetMode(Link)`+`SetReady(1)`；测试 183 Go + 18 Python |
| 1.3 | 2026-11-23 | 审计修复同步（历史，资源数字已被 1.4 取代）：当时尺寸 AkeMan 35,080/4,312、Arcade 31,464/4,312；Arcade 改用 `Sleep` 10ms 网格（OI-10 关闭）；`LinkTimeoutMs<=0` 回退 500ms；进入 Link 只清 `PS2Lost`，`SetReady(true)` 清全部锁存；非法模式号（>3）锁存 `FailsafeModeChange`（OI-16 关闭，新增 OI-20 跟踪 `FailsafeProtocol` 预留）；Arcade `Steering.*`/`IMU.ResetYaw` 返回 `UNSUPPORTED`；PID 增益 `0..10000`；`SetPulse` µs 夹紧；Status bit4=`HasIMU`；Arcade 声呐缓存/覆盖持久化（OI-19 关闭）、PS2 三态（OI-13 关闭）；驱动加固；host 帧队列与 GUI Link/Arm；测试 181 Go + 18 Python |
| 1.2 | 2026-11-22 | Task 21：旧 `pkg/*`、`sensor/*` 归档至 `legacy/`，`firmware/compilecheck` 删除（由两车构建替代）；AC-13/AC-17 闭环，OI-12 关闭；`pkg/` 仅剩 `protocol`、`textfmt`。终审修正：OLED 页分命令/数据两次事务（IF-I2C-02）、armed Link 最后驱动锁存（FR-LINK-08）、Stop/转换清动作、UI 热路径零分配、FR-SAFE-01 明确舵机定位例外、遥测 bit7 统一 failsafe；资源复测（旧基线，已被 1.3 取代） |
| 1.1 | 2026-11-22 | 按实现校正：安全 FSM 改为 FAILSAFE > READY > DISARMED 派生状态；PS2 恢复只清 `PS2Lost`；`SetReady(false)` 不清锁存；模式拒绝（BAD_PARAM/UNSUPPORTED/BUSY，状态不变）与 `control.SetMode` 回退分离；MPU 读 14B；FR-ACT-02/06 范围修正；新增 OI-19（Arcade 舵机缓存） |
| 1.0 | 2026-11-22 | 首次建立当前实现需求基线（Task 18）：HR/IF/FR/NFR/AC/OI 编号、两车画像、状态机、配置默认值、追溯矩阵 |
| — | 2026-11-22 | 设计批准：分层重写、单 10ms 环、页级 OLED、统一协议、Link 权限表 |
| — | 2026-11-20 | 历史版本：早期 `06-requirements-from-code.md` 快照（已移入 Git 历史，不再维护） |

## 13. 开放问题（OI）

| ID | 问题 | 默认/现状 | 需要谁确认 | 影响 |
|----|------|-----------|------------|------|
| OI-01 | Arcade 是否实际安装 ch0 转向舵机 | 当前 `HasSteeringServo=false`（还原原始代码） | 用户实车 | 若存在，需改配置并验证转向 |
| OI-02 | 避障默认 Tank 还是 Arc | 默认 `Tank`（保留现有行为） | 用户实车对比 | 转向半径/速度/磨损 |
| OI-03 | PS2 失联是否 disarm | 默认 `StopOnLinkLoss=true`（disarm） | 用户实车 | 操作便利性 vs 安全 |
| OI-04 | 遥测是否默认开启 | 当前两车都开（100ms） | 用户 | UART 带宽/日志噪声 |
| OI-05 | Link 是否长期保留 | 默认 `AllowLink=true` | 用户 | 远程驾驶安全面 |
| OI-06 | PS2 摇杆 ±90 还是 ±100 | 当前 ±90（驱动映射） | 用户实车 | 满舵/满油门行程 |
| OI-07 | Python GUI 是否必须同步 | CLI/pi4b 已同步；GUI 为可选 | 用户 | 交付范围 |
| OI-08 | 电池/稳压/驱动丝印规格未记录 | 仓库无标称电压/容量 | 用户硬件资料 | 电源验证无法闭环 |
| OI-09 | 实车 PID/trim/YawSign/LineOrder/阈值未标定 | 全部默认值 | 标定者 | 控制效果 |
| OI-10 | Arcade 是否改用固定 `Sleep` 网格 | **已解决（2026-11-23）**：Arcade 改用同款 `Sleep` 10ms 网格；当前 Flash 34,420B，余量 28,580B | 开发者 | 已关闭 |
| OI-11 | 避障单角 >1s/整体 >10s 硬超时未实现 | 当前固定 250ms×4 角 | 开发者/用户 | 异常场景有界性 |
| OI-12 | 旧 `pkg/`、`sensor/` 迁 `legacy/` | 已归档（2026-11-22 Task 21） | 开发者 | 已解决：根目录整洁/gofmt |
| OI-13 | Arcade PS2 本地 presence 一次失败即拆 | **已解决（2026-11-23）**：拆为 `ps2Present`（握手）/`ps2OK`（最近读取）/失败计数，连续 3 次失败才拆并允许 ≤1 次/秒重连 | 开发者 | 已关闭 |
| OI-14 | `host/gui/simulator.py` 旧帧 | 未迁移，标注历史 | 用户/开发者 | 误用风险 |
| OI-15 | 是否加 IWDG 看门狗 | 当前无 | 用户/开发者 | 主环卡死恢复 |
| OI-16 | `FailsafeModeChange`/`FailsafeProtocol` 未使用 | **已解决（2026-11-23）**：非法模式号（>3）经控制 API/测试兜底锁存 `FailsafeModeChange`；生产 host `SetMode` 拒绝 >3（`BAD_PARAM` 且不改状态），PS2 只发合法模式，故不是正常生产回退。`FailsafeProtocol` 仍预留，转 OI-20 | 开发者 | 已关闭 |
| OI-17 | 丢线停车未 `PID.Reset()` | 当前只在切模式/Link 超时 Reset | 开发者 | 恢复瞬间微分冲击 |
| OI-18 | 显示刷新与 10ms 预算 | DMA 路径非阻塞；回退阻塞约 23ms 在控制之后，未显式“超预算让位” | 开发者/实车 | 最坏节拍抖动；A1/A10 验证 |
| OI-19 | Arcade 舵机写入是否缓存 | **已解决（2026-11-23）**：Arcade 声呐写入按角度缓存（相同跳过 I2C）；主机 `Sonar.SetServoAngle` 在 `!Armed 或 Link` 下写持久覆盖，直到模式切换/非 Link 重新 arm/Stop 清除 | 开发者 | 已关闭 |
| OI-20 | `FailsafeProtocol` 仍未使用 | comm 层不锁存协议错误原因；当前坏帧直接丢弃、合法但越界的命令返回结果码 | 开发者 | 诊断信息（当前不影响安全） |
