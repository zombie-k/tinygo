# STM32F103C8T6 TinyGo 双车项目重构设计规格

- 日期：2026-11-22
- 状态：待用户评审
- 适用仓库：`/home/kekys/github/tinygo`
- 目标硬件：STM32F103C8T6（Blue Pill，64KB Flash / 20KB RAM）
- 入口：`app/stm32/akeman`、`app/stm32/arcade`

---

## 1. 背景与现状

仓库内有两台基于 STM32F103C8T6 的 TinyGo 小车，入口分别是：

| 入口 | 车型 | 当前代码量 | 能力 |
|---|---|---|---|
| `app/stm32/akeman/car.go` | 阿克曼：PCA9685 驱动前轮转向舵机 + 后轮差速 | 766 行 | PS2 手动、5 路循迹、超声波 + 双红外自动避障、MPU6050 偏航、OLED、UART |
| `app/stm32/arcade/car.go` | 纯差速（街机驱动） | 419 行 | PS2 手动、5 路循迹、超声波、OLED、UART 遥测 |

两者均可用 `tinygo build -target=bluepill` 编译通过。重构前资源占用：

| 固件 | code | data | bss | Flash 合计 | RAM |
|---|---:|---:|---:|---:|---:|
| akeman | 56,580 | 6,224 | 2,632 | **62,804 / 65,536（96%）** | 8,856 / 20,480 |
| arcade | 51,796 | 6,204 | 2,584 | **58,000 / 65,536（89%）** | 8,788 / 20,480 |

### 1.1 主要问题（详见后续 `docs/analysis.md`）

**P0（功能/安全）**

1. **akeman 油门二次缩放**：手动模式先算 `throttle = 摇杆 × level / 100`，`UpdateCarState` 又算 `baseSpeed = throttle × level / 100`；循迹模式 `throttle = level` 后同样再乘一次，实际等效 `level²`。
2. **串口协议三端不一致**：固件解析器要求 22 字节 `0x55 0xAA` 帧；`host/pi4b` 发送 8 字节 `0xAB` 帧；arcade 接收舵机值时用 `Uint16(payload[4:8])`，akeman 用 `Uint32(payload[4:8])`。
3. **OLED 阻塞主循环**：akeman I2C 只有 100kHz，每 100ms 全屏刷新约 90ms，期间 50ms 避障环与 10ms 循迹环无法按时执行。
4. **失联处理不完整**：手动/自动模式会停车，但循迹模式在 PS2 失联后仍继续行驶。
5. **两车 ready 语义不一致**：akeman `START` 切换，arcade `START` 只置 true、`SELECT` 置 false。

**P1（正确性/可维护性）**

6. 避障状态机存在不可达状态 `avoidScanTrigger`、`avoidScanWaitMeas`，并用全局 `isTriggered` 耦合 50ms 环与 100ms 环。
7. `L298N.SetSingleMotor` 把 `uint16(speed) == 0xFFFF` 当作“跳过”，导致目标速度 `-1` 被静默忽略。
8. `tool.Itoa` 不支持负数，遇到负值返回空串。
9. `pkg/dwt/dwt.go` 整个文件被注释；`stm32/stm32_ioctrlv2.go` 同样大段注释。
10. 仓库存在多套重复实现：`sensor/display` 与 `pkg/display`、`pkg/playstation` 与 `pkg/remote/playstation`、`sensor/motor/motor.go` 与 `sensor/motor/l298n.go`。
11. `pkg/uart/serial.go` 引用不存在的 `github.com/zombie-k/tinygo/protocol` 包。
12. 根目录有已编译二进制 `cmd`、`uart`；`app/stm32/akeman` 下有 `car.go.bak`、`car.go.bak2`。
13. 没有 README、Makefile、`.gitignore`、构建脚本或文档。

**P2（一致性/整洁度）**

14. 注释写 TB6612FNG，实际使用 L298N 驱动。
15. `ModeConfig`、`bluetooth` 等变量定义后未使用。
16. 大量中英文混排、gofmt 未执行、import 分组混乱。

---

## 2. 目标与非目标

### 2.1 目标

1. 以两个入口为切入点，消除重复，形成可读、可测试、可继续演进的固件结构。
2. 修复上述 P0/P1 中影响功能与安全的问题。
3. 对控制效果做有限、可回退的优化，并给出实车验证清单。
4. 重新设计 UART/蓝牙通信协议，固件与上位机同步落地。
5. 产出完整文档：分析、需求、实现说明、协议、硬件、验证。
6. 产出 Claude Code 可识别的系统提示词：根目录 `CLAUDE.md` + 项目技能。
7. 保证两车继续独立编译、独立烧录，akeman Flash 不超过 63KB。

### 2.2 非目标

- 不清理 `test/`、`terminal/`、`stm32/`、`xiangqian5/`、`examples/`、`sensor/display` 等实验或重复目录（本次只改两个入口及其直接依赖）。
- 不引入 RTOS、动态内存分配、文件系统或无线协议栈。
- 不在本次为两车增加编码器闭环速度控制（编码器仍只用于显示/遥测）。
- 不更换 MCU（若最终 Flash 无法压到 64KB，作为风险单独决策）。
- 不保证旧的 `pkg/ioctrl` 协议向后兼容；新协议替换两个固件与上位机的通信路径。
- 不追求“全仓库 `go build ./...` 通过”；遗留目录保持原状。

---

## 3. 已确认决策

| 决策项 | 结论 |
|---|---|
| 改动范围 | 两个入口 + 直接依赖的共享包；实验目录不动 |
| 行为策略 | 修明显 bug + 控制效果优化，需实车验证 |
| 验证条件 | 用户有实车，可烧录测试 |
| 系统提示词 | `CLAUDE.md` + `.claude/skills/stm32-tinygo-car/SKILL.md` |
| 需求文档口径 | 现状基线 + 改进项 |
| 协议范围 | 重新设计协议；固件 + 协议规范 + 上位机同步 |
| 车型结构 | akeman = 前轮转向 + 后轮差速；arcade = 左右轮差速 |
| 测试策略 | 纯逻辑抽包 + `go test`；硬件靠实车清单 |
| 重构路线 | 分层但轻量：两个 app + `pkg/car` + `pkg/protocol` |
| 目录结构 | 每车 `main.go` + `config.go`；共享纯逻辑只在 `pkg/car` |
| 调度方式 | 单 10ms 节拍 + 计数器；UART 接收 goroutine |
| 避障默认转向 | **弧线转向**，坦克式作为可配置备选 |

---

## 4. 目标架构

### 4.1 目录

```
app/stm32/akeman/
  main.go        引脚表、设备初始化、单循环、OLED 仪表盘、避障硬件执行
  config.go      车型参数：舵机脉宽、阈值、转向时长、限速、周期
app/stm32/arcade/
  main.go
  config.go
pkg/car/         不导入 machine，可在电脑上 go test
  motion.go      差速/阿克曼混控、限幅、舵机脉宽换算
  control.go     循迹 PID、偏航转向、防打转限幅
  mode.go        手动/循迹/Link 模式输出纯函数
  avoid.go       避障选向 + 非阻塞扫描状态机（注入时钟与距离）
pkg/protocol/    新协议帧定义、编解码、CRC-8（固件与上位机共用）
docs/            分析、需求、实现、协议、硬件、验证
CLAUDE.md        项目级系统提示词
.claude/skills/stm32-tinygo-car/
  SKILL.md       项目技能入口
  references/    引脚/协议/调试等按需加载资料
```

### 4.2 依赖规则

- `app/stm32/*` 可以导入 `machine`、现有驱动、`pkg/car`、`pkg/protocol`。
- `pkg/car` 不得导入 `machine` 或任何硬件驱动包；不得做 I/O；只使用标准库；所有函数可确定性测试。
- `pkg/protocol` 不导入 `machine`，只依赖 `encoding/binary` 等基础库；不得分配动态内存。
- 控制路径（`pkg/car`、`pkg/protocol`、模式循环）禁止堆分配，避免 TinyGo GC 抖动。
- 保留现有驱动包：`sensor/motor`（L298N）、`sensor/tracking`、`sensor/ultrasonic`、`sensor/mpu6050`、`pkg/encoder`、`pkg/device`、`pkg/display`、`pkg/remote`、`pkg/dwt`、`pkg/tool`。
- 不为两车引入 `Board` 结构体或 `boards/` 子包：两车独立编译，引脚表留在各自 `main.go`，避免运行时多态和不必要字段。

### 4.3 文件职责

- `main.go`：`init()` 初始化 UART/LED；`main()` 依次初始化 I2C、PCA9685、OLED、电机、编码器、传感器、PS2；随后进入单循环。
- `config.go`：只放可调参数和电磁兼容相关常量，不放硬件对象。
- `pkg/car`：只做数学与状态，不出现 `machine.Pin`、`I2C`、`pca9685`。

---

## 5. 调度设计

### 5.1 单 10ms 节拍

```go
ticker := time.NewTicker(10 * time.Millisecond)
tick := 0
for range ticker.C {
    tick++
    safetyCheck()                        // 10ms：ready/失联/越界
    drainUARTCommands()                  // 10ms：取最后一条待执行命令，并发送响应
    if tick%5 == 0 {                     // 50ms
        readPS2()
        serviceSonar()                   // 触发一次 Ping，并读取上一次结果
    }
    if tick%2 == 0 {                     // 20ms
        updateIMU()                      // 仅 akeman
        frame := currentMode.Update(now, inputs)
        applyDrive(frame)
    }
    if tick%10 == 0 { sendTelemetry() }  // 100ms
    if tick%25 == 0 { drawDashboard() }  // 250ms
}
```

执行顺序固定为：安全 → 输入 → 控制 → 通信 → 显示。控制永远先于显示，避免 OLED 刷新拖慢控制。

### 5.2 声呐

- 取消“预触发时刻 + `isTriggered`”机制。
- 每 50ms 调用一次 `ultrasonic.Trigger()`；Echo 中断在后台完成测量。
- 状态机读取“最近一次有效距离”；无新数据时沿用上一次有效值，超过 3 个周期无数据则视为无效。
- 4m 对应回波约 23ms，50ms 周期足够。

### 5.3 I2C 与显示

- 两车 I2C1 统一 400kHz（PB6/PB7）。
- OLED 全屏刷新降到 250ms 一次；akeman 从“100kHz、每 100ms 约 90ms 阻塞”降到“400kHz、每 250ms 约 23ms 阻塞”。
- MPU6050、PCA9685、OLED 共用 I2C1；所有 I2C 访问仍只在主循环内完成。
- 若 400kHz 在实车上因线长不稳定，`config.go` 可回退 100kHz，并把 OLED 周期调到 500ms。

### 5.4 UART 接收

- 保留一个轻量 goroutine 读 UART，只做协议解析，把“最后一条命令”写入固定长度结构（不动态分配），带序号/时间戳。
- 主循环每 10ms 取一次；命令执行后的响应在同一个 10ms 节拍内发送，不等到 100ms 遥测。
- 不允许多个 goroutine 写 I2C 或 UART 发送。
- UART 发送（遥测/响应）只由主循环执行。

---

## 6. 控制设计

### 6.1 坐标约定

- `throttle`：-100 后退，+100 前进。
- `turn`：-100 左转，+100 右转。
- 所有纯函数输出先夹到 [-100, 100]。
- 舵机前轮：`turn=-100` → `TurnMinPulseNs`（约 60°），`turn=+100` → `TurnMaxPulseNs`（约 120°）；安装方向不一致时在 `config.go` 翻转。

### 6.2 混控

`pkg/car/motion.go`：

```go
func Clamp100(v int32) int16
func ArcadeMix(throttle, turn int16) (left, right int16)
func AckermannMix(throttle, turn int16) (left, right int16)
func ServoTurnPulse(turn int16, cfg ServoConfig) int
func ServoAnglePulse(angle int, cfg ServoConfig) int
```

- 差速：`left = throttle + turn`，`right = throttle - turn`，各自限幅。
- 阿克曼：转向内侧轮降速、外侧轮保持：
  - `turn > 0`（右转）：`left = throttle`，`right = throttle × (100-turn) / 100`
  - `turn < 0`（左转）：`left = throttle × (100+turn) / 100`，`right = throttle`
  - `turn = 0`：两轮同速。

### 6.3 level 缩放修正

- `level` 只在模式层应用一次。
- 手动：`throttle = stickY × level / 100`。
- 循迹 / 自动：`throttle = level`。
- 底盘层 `applyDrive` 不再乘 `level`。
- 该修改会让相同 level 下车速明显变快，属于**必须实车验证**的行为变化。

### 6.4 转向增益

- 手动转向不再乘 `level`，改为 `turn = stickX × SteeringGainPct / 100`，默认 100。
- 低速时仍能打满方向；如手感过灵，降低 `SteeringGainPct`。
- 循迹仍按 `maxTurn = clamp(level×2, 30, 100)` 限幅，避免打转。

### 6.5 模式

| 模式 | throttle | turn | 备注 |
|---|---|---|---|
| Manual | `stickY × level / 100` | `stickX × SteeringGainPct / 100` | 前方红外触发时限油门至 30 |
| Tracker | `level` | `PID(err)/1000`，再限幅 | 切模式时 PID Reset |
| Auto | `level` | 避障状态机 | 仅 akeman |
| Link | UART 下发 | UART 下发 | 500ms 无刷新自动停车 |

- PS2 按键统一：`START` 切换 ready；`SELECT` 强制停车；`L1` 手动、`L2` 循迹、`Square` 自动（仅 akeman）；`Triangle/Cross` 调整 level ±10；`R1/R2` 清零。
- `ready=false`、手动/Link 模式失联、模式切换、输出越界：立即 `Stop()`。
- 循迹/自动模式在 PS2 失联时的行为由 `StopOnLinkLoss` 配置决定，默认 `true`（安全优先）。
- 循迹 PID 默认仍为 `Kp=300, Ki=0, Kd=800`，积分限幅 100000；参数移入 `config.go`。

### 6.6 安全联锁

每个 10ms 节拍检查：

1. `ready` 为 false → 电机停、转向回中。
2. 手动/Link 模式下 PS2/UART 超时 → 停车。
3. 输出钳位，禁止 `-1` 之类的哨兵值绕过。
4. 模式切换时清空避障状态、PID 积分。
5. 任何未知模式 → 回到 Manual 并停车。

---

## 7. 避障状态机（akeman）

### 7.1 位置与接口

`pkg/car/avoid.go` 实现纯状态机：

```go
type AvoidInput struct {
    NowMs       int64
    DistanceMM  int32 // -1 表示无新数据
    IRLeft      bool
    IRRight     bool
    YawCentiDeg int32
    HasIMU      bool
    Connected   bool
    BaseThrottle int16
}

type AvoidOutput struct {
    Throttle      int16
    Turn          int16
    SonarAngle    int
    State         AvoidState
}
```

硬件执行（PWM、舵机、声呐触发、MPU 读取）留在 akeman `main.go`。

### 7.2 状态

```
Idle → Stop → ScanServo → Settle → Measure → (下一个角度) → Decide
     → Turn → SettleAfterTurn → Cooldown → Idle
```

- `ScanServo`：设置超声波舵机到当前角度。
- `Settle`：等待 300ms（可配），让舵机到位。
- `Measure`：读取最近一次有效距离；连续 3 个 50ms 周期无有效值按 999mm 处理。
- `Decide`：融合红外并选向。
- `Turn`：默认弧线转向；有 MPU 时按偏航角结束，无 MPU 时按时间兜底。
- `Cooldown`：300ms，避免立即重复触发。

### 7.3 扫描角度

`[左90, 左45, 右45, 右90]` 对应舵机角度 `[180, 135, 45, 0]`，中心 90°。

### 7.4 融合与选向

- 左侧红外触发 → 左 90/左 45 距离置 0。
- 右侧红外触发 → 右 45/右 90 距离置 0。
- 四个方向都小于 `ObstacleDistThresholdMM`（默认 350mm）→ 180° 调头。
- 否则选择最大距离方向：
  - 若 45° 方向距离与最优方向相差不超过 `Prefer45HysteresisMM`（默认 100mm），优先 45°，减少过度转向。
  - 否则按最优方向执行 90° 或 45° 转向。

### 7.5 转向执行

- **默认弧线转向**：前轮打向目标方向，油门 `ArcTurnThrottlePct`（默认 60），按偏航角结束。
- **坦克式备选**：`TurnMode=Tank` 时保留现有“前轮打角 + 左右轮反向”方式，便于对比。
- 目标角：45° / 90° / 180°；容差 5°；超时兜底（45° 2.5s、90° 3s、180° 4s，可配）。
- 偏航方向由 `YawInvert` 配置；实车先做“右转偏航是否为正”的标定。
- 若 MPU 不可用，自动退化为按时间结束。

### 7.6 行为变化清单（需实车验证）

1. level 只乘一次 → 同 level 车速变快。
2. 手动转向不随 level 缩小。
3. 避障默认弧线转向（原坦克式）。
4. 扫描等待 500ms → 300ms。
5. 连续 Ping 替代预触发。
6. 45° 优先与 300ms 冷却。
7. 手动/Link 失联停车；循迹/自动默认也停车（可配）。
8. PS2 `START/SELECT` 语义统一。

---

## 8. 通信协议

### 8.1 帧格式

```
偏移  字段      长度   说明
0     SYNC0     1     0xAA
1     SYNC1     1     0x55
2     VER       1     0x01
3     TYPE      1     0x01=REQ 0x02=RSP 0x03=EVT
4     DEV       1     设备类型
5     CMD       1     命令
6     SEQ       1     序号，响应/遥测回填
7     LEN       1     载荷长度 0..32
8..N  PAYLOAD   LEN   大端序
N+1   CRC8      1     多项式 0x07，初值 0x00，覆盖 VER..PAYLOAD
N+2   TAIL      1     0xED
```

- 最长 42 字节。
- 解析器：逐字节状态机；CRC 或 TAIL 失败时回到寻找 `0xAA 0x55`。
- 不转义载荷；靠 LEN 定界。
- 所有多字节字段为大端序。

### 8.2 设备与命令

| DEV | 名称 | 命令 |
|---|---|---|
| 0x00 | System | 0x00 Stop、0x01 Ping、0x02 GetStatus、0x10 SetMode、0x11 SetTelemetry、0x12 SetReady、0xFF Reset |
| 0x01 | Chassis | 0x00 Stop、0x01 SetDrive(throttle i8, turn i8)、0x02 SetWheel(left i8, right i8)、0x03 SetPID(Kp/Ki/Kd 各 int16)、0x04 SetLevel(u8) |
| 0x02 | Steering | 0x01 SetAngle(u8)、0x02 SetPulse(u16)、0x03 Center |
| 0x03 | Sonar | 0x01 Read、0x02 SetServoAngle(u8) |
| 0x04 | Tracker | 0x01 Read |
| 0x05 | IMU | 0x01 ReadYaw、0x02 ResetYaw |

- 响应载荷首字节为结果码：0 OK、1 坏帧、2 未知命令、3 参数错误、4 忙、5 未 ready。
- 主动事件：`EVT System.Telemetry (0x20)`、`Obstacle (0x21)`、`ModeChanged (0x22)`、`Error (0x23)`。

### 8.3 遥测载荷（16 字节）

| 偏移 | 类型 | 字段 |
|---|---|---|
| 0 | u8 | mode |
| 1 | u8 | flags：bit0 ready、bit1 PS2、bit2 avoiding、bit3 obstacle、bit4 IMU、bit5 line active、bit6 Link、bit7 error |
| 2 | i8 | throttle |
| 3 | i8 | turn |
| 4-5 | u16 | distance mm，0xFFFF 无效 |
| 6-7 | u16 | 红外掩码 |
| 8-9 | u16 | 循迹掩码（bit0-4） |
| 10-11 | i16 | yaw（0.01°，回绕） |
| 12-13 | i16 | 左轮速度（原始计数） |
| 14-15 | i16 | 右轮速度（原始计数） |

### 8.4 控制仲裁

- PS2 连接时优先；UART 只读遥测/查询。唯一例外是主机显式发送 `System.SetMode(3)` 进入 Link 模式，此时 UART 控制优先，直到退出 Link。
- `ModeLink=3`：由 UART `SetMode(3)` 进入，自动 `ready=true`；`Chassis.SetDrive/SetWheel` 生效，500ms 无新命令自动停车并退出 ready。
- 退出 Link（`SetMode(0/1/2)` 或超时）恢复 PS2。
- Link 模式下的命令不持久化到 Flash。

### 8.5 上位机

- 新增 `host/link`：串口连接与收发封装，供各上位机共用。
- `host/ioctrl`：改用 `pkg/protocol` + `host/link`，提供 `drive/stop/mode/pid/servo/sonar/status` 等子命令。
- `host/gui`：抽出 `protocol.py`，按新帧解析遥测并绘图；PID 参数用新命令下发。
- `host/pi4b`、`host/gamepad`：本次不迁移，文档标注为遗留工具；新控制请使用 `host/ioctrl`。
- `docs/protocol.md`：完整帧表、命令表、hex 示例、CRC 示例、时序图、错误码。

---

## 9. 文档与系统提示词

| 文件 | 内容要求 |
|---|---|
| `README.md` | 项目定位、两车差异、构建/烧录命令、目录导航 |
| `docs/analysis.md` | 现状架构图、逐包职责、问题清单（P0/P1/P2）、修复映射、风险 |
| `docs/requirements.md` | 现状需求基线 + 改进项；用例、FR/NFR/HR/IF 编号、状态机、验收标准、追溯矩阵 |
| `docs/implementation.md` | 实现说明：目录职责、初始化顺序、单循环时序、模式/避障状态机、协议调用链、关键代码段带注释 |
| `docs/protocol.md` | 新协议规范与示例 |
| `docs/hardware.md` | 两车引脚表、接线、供电、舵机/电机参数、常见故障与排查 |
| `docs/verification.md` | 编译检查、单元测试、逐项实车清单、回归记录表 |
| `CLAUDE.md` | 项目系统提示词：结构、约束、构建/测试命令、改动规范、验证流程、禁止事项 |
| `.claude/skills/stm32-tinygo-car/SKILL.md` | 技能入口：何时使用、工作流、构建/烧录、调试步骤、参考文件索引 |
| `.claude/skills/stm32-tinygo-car/references/*.md` | 引脚、协议、故障排查、控制参数等按需加载资料 |

`CLAUDE.md` 必须明确：

- 两车独立编译：`tinygo build -target=bluepill -size short ./app/stm32/akeman` 与 `.../arcade`。
- 改完必须报告 Flash/RAM；akeman Flash 不得超过 63KB。
- 纯逻辑只能放 `pkg/car`；不得在 `pkg/car` 引入 `machine`。
- 不修改遗留实验目录（除非任务明确要求）。
- 控制参数未经实车验证不得声称“已调好”。
- 先跑 `gofmt`、`go test ./pkg/car ./pkg/protocol`，再编译两车。

---

## 10. 测试与验证

### 10.1 电脑侧

- `go test ./pkg/car ./pkg/protocol`
- `pkg/car` 覆盖：
  - 差速/阿克曼混控与限幅
  - 舵机脉宽换算边界
  - 循迹误差→转向、动态限幅
  - 偏航误差→转向、按角度结束判断
  - 避障选向：单侧红外、双侧红外、全阻塞、45° 优先、无回波
  - 避障状态机：正常扫描、超时、冷却、断连
- `pkg/protocol` 覆盖：
  - 请求/响应/遥测往返
  - CRC 正确性与错误帧
  - 噪声/截断/尾字节错误后的重同步
  - 固定 golden 帧
- `gofmt -l` 无输出。

### 10.2 编译与资源

- 两车 `tinygo build -target=bluepill -size short`。
- 每次重构阶段记录 Flash/RAM；akeman 上限 63,000 字节左右，超限先做字符串/协议/显示优化。
- 构建命令写入 `README.md` 与 `CLAUDE.md`。

### 10.3 实车清单

每项记录“通过/失败/现象”：

1. 上电、LED、OLED、UART 启动日志。
2. PS2 连接、按键映射、ready 切换、SELECT 停车。
3. 手动前进/后退/左转/右转；level 逐级变化。
4. 低速转向是否有效（SteeringGainPct）。
5. 5 路循迹：直行、左弯、右弯、丢线。
6. 超声波距离显示与实际距离对比。
7. 避障：左/右/双侧红外、正前方 35cm 障碍、四方向扫描、45/90/180 转向。
8. 弧线转向 vs 坦克转向对比，记录通过性。
9. MPU 偏航标定：右转偏航符号、90° 转向误差。
10. Link 模式：上位机控制、500ms 超时停车、模式切换恢复 PS2。
11. 遥测与 OLED 数据一致。
12. 连续运行 10 分钟，观察复位、I2C 死锁、PS2 掉线。

---

## 11. 资源预算与降级顺序

akeman 只有约 2.7KB Flash 余量。实施时按以下顺序处理超限：

1. 用 `tool.Itoa`（`pkg/tool`）和自写 bool 转换替换 `strconv`（两车当前都用 `strconv`）。
2. 新协议替换旧 `pkg/ioctrl` 编解码，不并存。
3. 删除不可达状态、未使用函数与重复脉宽换算。
4. 降低 OLED 刷新频率或减少固定显示行。
5. 降低遥测频率（100ms → 200ms）。
6. 最后才考虑换 STM32F103CBT6（128KB）或裁剪功能；需用户确认。

RAM 预算：当前 8.9KB/20KB，新增状态均为固定大小结构，不引入动态分配。

---

## 12. 风险与待验证项

| 风险 | 影响 | 缓解 |
|---|---|---|
| akeman Flash 超限 | 无法烧录 | 按第 11 节顺序优化；每步测尺寸 |
| 默认弧线转向未实车验证 | 避障通过性变化 | 保留坦克式配置；实车对比后定默认 |
| MPU 偏航符号/漂移 | 转向结束不准 | 提供 `YawInvert` 与标定流程；无 IMU 时按时间兜底 |
| I2C 400kHz 线长不稳 | OLED/MPU 异常 | `config.go` 可回退 100kHz，OLED 500ms |
| 连续 Ping 回波串扰 | 距离偶发异常 | 3 周期无有效值判定；保留 50ms 间隔 |
| 失联停车策略误伤循迹 | 循迹中途停车 | `StopOnLinkLoss` 可配，实车确认 |
| 新协议与旧上位机不兼容 | 旧工具失效 | 文档标注版本；上位机同步更新 |
| L298N 修复 -1 哨兵后行为变化 | 极低速输出变化 | 单元测试覆盖 -100..100 全范围 |
| TinyGo 定时器抖动 | 控制周期不稳 | 单 10ms 节拍；按时间戳计算转向结束，不按 tick 累加 |

---

## 13. 实施阶段（高层）

1. **基线**：补 `README.md`/`.gitignore`/构建命令；记录两车尺寸；写 `docs/analysis.md` 初稿。
2. **纯逻辑**：新增 `pkg/car` 与单元测试；从现有代码抽取混控、舵机换算、循迹、偏航、避障决策。
3. **协议**：新增 `pkg/protocol` 与测试；实现新帧编解码。
4. **arcade 重构**：改用 `pkg/car` + `pkg/protocol`，修 L298N 哨兵、统一 ready；编译并记录尺寸。
5. **akeman 重构**：单循环调度、修 level 二次缩放、连续 Ping、弧线避障、OLED 250ms；编译并记录尺寸。
6. **上位机**：新增 `host/link`，更新 `host/ioctrl`、`host/gui`；`host/pi4b`、`host/gamepad` 标记为遗留。
7. **文档与提示词**：`docs/requirements.md`、`docs/implementation.md`、`docs/protocol.md`、`docs/hardware.md`、`docs/verification.md`、`CLAUDE.md`、技能文件。
8. **验证**：单元测试、gofmt、两车构建、实车清单；把结果写回 `docs/verification.md`。

详细任务拆分由后续实施计划（`superpowers:writing-plans`）产出。

---

## 14. 附录：当前引脚表（重构基线）

### 14.1 akeman

| 功能 | 引脚 | 备注 |
|---|---|---|
| UART1 | PA9/PA10 | 115200 |
| LED | machine.LED（PC13） | 启动闪烁/心跳 |
| 电机 PWM | PB8/PB9 | TIM4 |
| 电机方向 | PB15/PB14/PB13/PB12 | AIN1/AIN2/BIN1/BIN2 |
| 左编码器 | PA6/PA7 | TIM3 硬件正交 |
| 右编码器 | PA1/PA0 | TIM2 硬件正交 |
| 超声波 | Trig PB10 / Echo PB11 | DWT 中断计时 |
| 红外 | PC15（左）/ PB1（右） | 上拉输入，低有效 |
| PS2 | CLK PA5 / SEL PA4 / CMD PA3 / DAT PA2 | 软件 SPI |
| 循迹 | PA15/PB3/PB4/PB5/PC1 | 上拉输入，低有效 |
| I2C1 | PB6/PB7 | 100kHz（重构后 400kHz） |
| OLED | 0x3C | SSD1306 128×64 |
| PCA9685 | 0x40 | 20ms 周期 |
| MPU6050 | 0x68 | I2C1 同总线 |

### 14.2 arcade

与 akeman 相同，差异：

- 循迹第 5 路为 PC14（akeman 为 PC1）。
- 无 MPU6050。
- 无前轮转向舵机输出（PCA9685 只驱动超声波舵机）。
- I2C 当前已是 400kHz。

### 14.3 舵机参数

- 周期：20ms。
- 通用角度范围：0.5ms～2.5ms。
- 前轮转向限制：1.166ms（约 60°）～1.833ms（约 120°），中心 1.5ms。
- 超声波舵机：0°～180° 对应 0.5ms～2.5ms，中心 90°。

---

## 15. 验收标准

1. 两车 `tinygo build -target=bluepill -size short` 成功，akeman Flash ≤ 63KB。
2. `go test ./pkg/car ./pkg/protocol` 全部通过；`gofmt -l` 无输出。
3. 两个入口不再各自重复实现舵机换算、混控、PS2 初始化、UART 协议解析。
4. 手动模式 level 只缩放一次；`-1` 速度不再被静默忽略。
5. 新协议请求/响应/遥测在固件与上位机之间互通；错误帧能重同步。
6. 避障无不可达状态，扫描约 1.4s，默认弧线转向，坦克式可切换。
7. `CLAUDE.md` 与项目技能可被 Claude Code 识别，并准确描述构建/约束/验证流程。
8. `docs/requirements.md` 能独立作为重新设计需求的输入；`docs/implementation.md` 能让新开发者按文档完成构建与调试。
9. 实车清单全部有记录，未通过项在 `docs/verification.md` 中标注原因与后续动作。
