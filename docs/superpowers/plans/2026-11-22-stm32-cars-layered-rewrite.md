# STM32F103C8T6 双车固件分层重写 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 把现有双车固件迁移到严格 `firmware/internal` 布局，建立可 host test 的纯控制核心与统一协议，修复安全/驱动缺陷，并产出六类文档与 Claude Code 提示词。

**Architecture:** `firmware/{akeman,arcade}` 只做硬件装配与 10ms 单循环；算法在 `firmware/internal/control`（纯包），协议命令处理在 `firmware/internal/comm`（纯包），驱动在 `firmware/internal/drivers/*`；`pkg/{protocol,textfmt}` 是固件/上位机共享纯包；`legacy/` 是旧代码冻结快照。迁移采用 strangler：旧 `pkg/`、`sensor/` 在两车切换完成前保持原位，最后整体迁入 `legacy/`。

**Tech Stack:** TinyGo 0.44.0、Go 1.25.1、`-target=bluepill`、STM32F103C8T6、PCA9685、SSD1306、HC-SR04、MPU6050、PS2、L298N。

**Spec:** `docs/superpowers/specs/2026-11-22-stm32-cars-layered-rewrite-design.md`

## Global Constraints

- MCU：STM32F103C8T6，64KB Flash / 20KB RAM；TinyGo target `bluepill`。
- 两车 Flash ≤ 63,000 字节，RAM ≤ 12KB；每阶段记录 `-size short`。
- 纯包（`firmware/internal/control`、`firmware/internal/comm`、`pkg/protocol`、`pkg/textfmt`）不得导入 `machine`、驱动或 `time`；时间以 `nowMs int64` 注入。
- 单 10ms 主循环；所有 I2C/UART 写只在主循环；UART RX goroutine 只解析并入 `Mailbox`。
- 控制周期：PS2 50ms、超声 50ms、循迹 10ms、IR 50ms、MPU 20ms、编码器 100ms、遥测 100ms、OLED 绘制 250ms、OLED 每页 20ms。
- 安全门：`Armed && !Failsafe` 才允许执行器输出；PS2 连续 3 次失败（约 150ms）停车 disarm；Link 500ms 无驱动命令停车 disarm。
- PS2 默认 `START` 切换 armed、`SELECT` 急停；Link 中 `START` 无效、`SELECT` 有效；退出 Link 一律 disarm。
- 上位机权限：非 Link 只读 + 急停；PID/level/舵机仅 `disarmed` 可改；驱动仅 Link。
- PS2 主路径 `ReadGamepadFast` 单次 ≤5ms、不 reconfig；reconfig 只在 `Armed=false` 时、≤1 次/秒。
- 协议：`AA 55` 同步、VER 1、CRC-8 poly 0x07 init 0、TAIL 0xED、最大 42 字节；LEN>32 拒绝。
- 显示：生产路径无 DMA、无 `i2cbus`；页级阻塞，每页两次事务共 133 字节。
- 纯包测试：`go test ./firmware/internal/control ./firmware/internal/comm ./pkg/protocol ./pkg/textfmt`。
- 格式检查：`gofmt -l firmware pkg host` 无输出。
- 每个 commit 结尾加：`Co-Authored-By: Claude Opus 4.8 <noreply@anthropic.com>`。
- 不删除历史/实验内容，只迁 `legacy/`；`legacy/README.md` 标注“不保证可编译”。

## Review Focus

- **PS2 失联时 Tracker/Auto 继续行驶**：失联 → 停车、回中、disarm；Task 7 测试 `TestUpdateSafetyPS2Loss`，Task 7 `TestUpdateAutoDisarm`。
- **避障坦克转向期间 SELECT/失联**：立即停止，不能等超时；Task 6 `TestAvoidDisarmStopsTurn`，Task 7 `TestUpdateSELECTStops`。
- **UART 坏帧/截断/噪声**：不能 panic，必须重同步到下一帧；Task 8 `TestDecoderBadCRCResync`、`TestDecoderTruncated`。
- **循迹传感器顺序/符号**：`Tracking1` 在左/右两种 `LineSensorOrder` 都要向线修正；Task 5 `TestLineErrorOrders`、`TestTrackerTurnSign`。
- **MPU 缺失/偏航无效**：避障转弯退化为时间结束，不能卡死；Task 6 `TestAvoidTurnTimeFallback`。

---

### Task 1: 迁移固件入口与上位机 CLI 路径

**Files:**
- Move: `app/stm32/akeman` → `firmware/akeman`
- Move: `app/stm32/arcade` → `firmware/arcade`
- Move: `host/ioctrl` → `host/ioctl`
- Modify: `CLAUDE.md`、`AGENTS.md`、`.claude/commands/build-cars.md`、`.claude/rules/stm32-firmware.md`

**Interfaces:**
- Consumes: 现有两车 `package main` 与 `host/ioctrl`。
- Produces: 构建路径 `./firmware/akeman`、`./firmware/arcade`、`./host/ioctl`。

- [ ] **Step 1: 移动目录**

```bash
mkdir -p firmware
git mv app/stm32/akeman firmware/akeman
git mv app/stm32/arcade firmware/arcade
git mv host/ioctrl host/ioctl
rmdir app/stm32 app 2>/dev/null || true
```

- [ ] **Step 2: 更新文档与 Claude 命令中的路径**

```bash
perl -pi -e 's#app/stm32#firmware#g; s#host/ioctrl#host/ioctl#g' \
  CLAUDE.md AGENTS.md .claude/commands/build-cars.md .claude/rules/stm32-firmware.md
```

- [ ] **Step 3: 验证两车仍可编译**

Run:
```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade
```
Expected: 两条命令 exit 0；记录输出的 Flash/RAM（基线约 akeman 57,752 / 6,208，arcade 58,200 / 8,920）。

- [ ] **Step 4: 验证上位机旧 CLI 仍可构建**

Run: `go build ./host/ioctl`
Expected: exit 0（此时仍导入旧 `pkg/ioctrl`，属迁移期）。

- [ ] **Step 5: Commit**

```bash
git add -A
git commit -m "chore: move firmware entries to firmware/ and rename host ioctl"
```

---

### Task 2: 归档实验目录、未用旧包与根目录清理

**Files:**
- Move: `test/ terminal/ xiangqian5/ stm32/ examples/` → `legacy/`
- Move: `host/test` → `legacy/host/test`；`host/uart` → `legacy/host/uart`
- Move: `pkg/{playstation,dma,uart,oled-display}` → `legacy/pkg/`
- Move: `sensor/{display,ir,ir_remote,sound,mpu6050dmp}` → `legacy/sensor/`
- Move: `utils/bluetooth` → `host/bluetooth`
- Move: `firmware/akeman/_bak` → `legacy/akeman-bak`
- Move: `docs/stm32-project` → `docs/archive/stm32-project`
- Delete: 根目录编译产物 `cmd`、`uart`
- Create: `legacy/README.md`
- Modify: `.gitignore`、legacy 内部 import

**Interfaces:**
- Consumes: 生产入口只依赖仍留在原位的旧 `pkg/{board,device,display,dwt,encoder,i2cbus,ioctrl,oleddma,pid,remote,servoctrl,tool}` 与 `sensor/{motor,tracking,ultrasonic,mpu6050}`。
- Produces: `legacy/` 自包含归档；生产两车仍编译。

- [ ] **Step 1: 归档实验目录**

```bash
mkdir -p legacy/host legacy/pkg legacy/sensor
git mv test legacy/test
git mv terminal legacy/terminal
git mv xiangqian5 legacy/xiangqian5
git mv stm32 legacy/stm32
git mv examples legacy/examples
git mv host/test legacy/host/test
git mv host/uart legacy/host/uart
[ -d firmware/akeman/_bak ] && git mv firmware/akeman/_bak legacy/akeman-bak
```

- [ ] **Step 2: 归档未被生产导入的旧包**

```bash
git mv pkg/playstation legacy/pkg/playstation
git mv pkg/dma legacy/pkg/dma
git mv pkg/uart legacy/pkg/uart
git mv pkg/oled-display legacy/pkg/oled-display
git mv sensor/display legacy/sensor/display
git mv sensor/ir legacy/sensor/ir
git mv sensor/ir_remote legacy/sensor/ir_remote
git mv sensor/sound legacy/sensor/sound
git mv sensor/mpu6050dmp legacy/sensor/mpu6050dmp
```

- [ ] **Step 3: 迁移蓝牙脚本与文档**

```bash
git mv utils/bluetooth host/bluetooth
git rm host/bluetooth/.aaa.py.swp 2>/dev/null || true
mkdir -p docs/archive
git mv docs/stm32-project docs/archive/stm32-project
```

- [ ] **Step 4: 删除编译产物并更新 .gitignore**

```bash
git rm cmd uart
grep -q '^/cmd$' .gitignore || printf '\n/cmd\n/uart\n*.elf\n*.bin\n*.hex\n.idea/\n*.swp\n' >> .gitignore
```

- [ ] **Step 5: 更新 legacy 内部 import**

```bash
grep -rl 'github.com/zombie-k/tinygo' legacy | while read -r f; do
  perl -pi -e '
    s#github.com/zombie-k/tinygo/pkg/playstation#github.com/zombie-k/tinygo/legacy/pkg/playstation#g;
    s#github.com/zombie-k/tinygo/pkg/dma#github.com/zombie-k/tinygo/legacy/pkg/dma#g;
    s#github.com/zombie-k/tinygo/pkg/uart#github.com/zombie-k/tinygo/legacy/pkg/uart#g;
    s#github.com/zombie-k/tinygo/pkg/oled-display#github.com/zombie-k/tinygo/legacy/pkg/oled-display#g;
    s#github.com/zombie-k/tinygo/sensor/display#github.com/zombie-k/tinygo/legacy/sensor/display#g;
    s#github.com/zombie-k/tinygo/sensor/ir_remote#github.com/zombie-k/tinygo/legacy/sensor/ir_remote#g;
    s#github.com/zombie-k/tinygo/sensor/ir#github.com/zombie-k/tinygo/legacy/sensor/ir#g;
    s#github.com/zombie-k/tinygo/sensor/sound#github.com/zombie-k/tinygo/legacy/sensor/sound#g;
    s#github.com/zombie-k/tinygo/sensor/mpu6050dmp#github.com/zombie-k/tinygo/legacy/sensor/mpu6050dmp#g;
  ' "$f"
done
```

- [ ] **Step 6: 写 legacy/README.md**

内容必须包含：归档目的、目录地图、`legacy` 不参与正式构建、不保证 `go build`、旧 import 已改到 `legacy/...`、生产入口在 `firmware/`。

- [ ] **Step 7: 验证生产两车**

Run:
```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade
go build ./host/ioctl
```
Expected: 全部 exit 0；两车尺寸与 Task 1 一致（允许少量因路径/无行为变化）。

- [ ] **Step 8: Commit**

```bash
git add -A
git commit -m "chore: archive experiments and legacy packages under legacy/"
```

---

### Task 3: `pkg/textfmt` 负数安全格式化

**Files:**
- Create: `pkg/textfmt/textfmt.go`
- Test: `pkg/textfmt/textfmt_test.go`
- Modify: `pkg/tool/tool.go`（`Itoa` 改为委托 `textfmt.Itoa`）

**Interfaces:**
- Produces: `func Itoa(v int) string`、`func HexString(v uint32) string`、`func Clamp16(v int32) int16`（-100..100，兼容旧 API）。

- [ ] **Step 1: 写失败测试**

```go
func TestItoa(t *testing.T) {
    cases := []struct{ in int; want string }{
        {0, "0"}, {42, "42"}, {-1, "-1"},
        {-2147483648, "-2147483648"}, {2147483647, "2147483647"},
    }
    for _, c := range cases {
        if got := Itoa(c.in); got != c.want {
            t.Fatalf("Itoa(%d) = %q, want %q", c.in, got, c.want)
        }
    }
}

func TestHexString(t *testing.T) {
    if got := HexString(0xDEADBEEF); got != "0xDEADBEEF" {
        t.Fatalf("HexString = %q", got)
    }
}

func TestClamp16(t *testing.T) {
    if Clamp16(-101) != -100 || Clamp16(101) != 100 || Clamp16(50) != 50 {
        t.Fatal("Clamp16")
    }
}
```

- [ ] **Step 2: 运行并确认失败**

Run: `go test ./pkg/textfmt`
Expected: FAIL，`undefined: Itoa`。

- [ ] **Step 3: 实现**

`Itoa` 用 `uint64` 幅度处理 `MinInt`（`u = uint64(-(v+1)) + 1`），负号前置，手工除 10 构造字符串；`HexString` 输出 `0x` + 8 位大写十六进制；`Clamp16` 夹到 [-100,100]。不要用 `strconv`。

- [ ] **Step 4: 运行测试**

Run: `go test ./pkg/textfmt`
Expected: PASS。

- [ ] **Step 5: 让旧 `pkg/tool.Itoa` 委托新实现**

Modify `pkg/tool/tool.go`：`func Itoa(val int) string { return textfmt.Itoa(val) }`，删除旧循环。Run `go test ./pkg/textfmt` again（`pkg/tool` 仍因 `runtime/volatile` 不能 host test，仅靠两车构建验证）。

- [ ] **Step 6: Commit**

```bash
git add pkg/textfmt pkg/tool/tool.go
git commit -m "feat(textfmt): support negative integers in Itoa"
```

---

### Task 4: `firmware/internal/control` 类型、混控、PID

**Files:**
- Create: `firmware/internal/control/types.go`
- Create: `firmware/internal/control/math.go`
- Create: `firmware/internal/control/pid.go`
- Test: `firmware/internal/control/math_test.go`
- Test: `firmware/internal/control/pid_test.go`

**Interfaces (Produces):**

```go
type Mode uint8
const (ModeManual Mode = iota; ModeTracker; ModeAuto; ModeLink)

type ChassisKind uint8
const (ChassisAckermann ChassisKind = iota; ChassisArcade)

type LineOrder uint8
const (LineTracking1Leftmost LineOrder = iota; LineTracking1Rightmost)

type LostLinePolicy uint8
const (LostLineSearchThenStop LostLinePolicy = iota; LostLineContinue; LostLineStop)

type AvoidTurnMode uint8
const (AvoidTurnTank AvoidTurnMode = iota; AvoidTurnArc)

type FailsafeReason uint8
const (FailsafeNone FailsafeReason = iota; FailsafeDisarmed; FailsafePS2Lost; FailsafeLinkLost; FailsafeModeChange; FailsafeProtocol)

type ServoConfig struct { MinPulseNs, MidPulseNs, MaxPulseNs, TrimNs int32 }

type Config struct {
    DefaultMode Mode
    Chassis ChassisKind
    AllowAuto, AllowLink bool
    HasSteeringServo, HasIMU bool
    MaxLevel int16
    SteeringGainPct int16
    Servo ServoConfig
    IRThrottleLimit int16
    ObstacleDistThresholdMM int32
    SonarValidWindowMs int64
    ScanSettleMs int64
    AvoidCooldownMs int64
    AvoidPrefer45HysteresisMM int32
    AvoidTurnMode AvoidTurnMode
    TankTurnSpeedPct int16
    ArcTurnThrottlePct int16
    Turn45TimeoutMs, Turn90TimeoutMs, Turn180TimeoutMs int64
    TurnToleranceCentiDeg int32
    YawSign int32
    TrackerKp, TrackerKi, TrackerKd, TrackerMaxIntegral int32
    TrackerLostLineMs int64
    LostLinePolicy LostLinePolicy
    LineOrder LineOrder
    StopOnLinkLoss bool
    LinkTimeoutMs int64
}

type Safety struct { Armed, Failsafe bool; Reason FailsafeReason; PS2OK, HostOK bool }
type PS2Input struct { Attempted, Present bool; LX, LY, RX, RY int16; Buttons, Pressed uint16 }
type HostInput struct { DriveSet bool; Throttle, Turn int16; WheelSet bool; Left, Right int16; LastDriveMs int64 }
type Inputs struct { NowMs int64; PS2 PS2Input; IRLeft, IRRight bool; Line [5]bool; SonarMM int32; SonarValid bool; YawCentiDeg int32; IMUOK bool; EncLeft, EncRight int32; Host HostInput }

type FrameFlags uint8
const (FlagAvoiding FrameFlags = 1 << iota; FlagLineActive; FlagObstacle; FlagModeChanged)

type DriveFrame struct { Mode Mode; Throttle, Turn int16; Left, Right int16; Steering int16; SonarAngle int16; Flags FrameFlags }

type LineState struct { LastError int32; LostSinceMs int64; Lost, Active bool }
type AvoidPhase uint8
const (AvoidIdle AvoidPhase = iota; AvoidStopping; AvoidScanSet; AvoidScanSettle; AvoidScanSample; AvoidChoose; AvoidTurn; AvoidCooldown)
type AvoidState struct { Phase AvoidPhase; AngleIndex int; Dists [4]int32; TurnLeft bool; TargetCentiDeg int32; TurnTimeoutMs int64; PhaseStartMs int64; StartYaw int32; CooldownStartMs int64 }
type State struct { Mode Mode; Level int16; Safety; PID PID; Line LineState; Avoid AvoidState; PS2FailCount uint8; PS2EverConnected bool; TelemetryEnabled bool; LinkStartMs int64 }

type HostPermission uint8
const (PermRead HostPermission = iota; PermStop; PermTune; PermDrive)

func NewState(cfg Config) State
func NewPID(kp, ki, kd, maxIntegral int32) PID
func SetPID(p *PID, kp, ki, kd int32)
func (p *PID) Reset()
func (p *PID) ComputeError(err int32) int32
func Clamp100(v int32) int16
func ArcadeMix(throttle, turn int16) (left, right int16)
func AckermannMix(throttle, turn int16) (left, right int16)
func TankMix(speed int16, turnLeft bool) (left, right int16)
func TurnPulseNs(turn int16, cfg ServoConfig) int32
func ApplySafety(st *State, f DriveFrame) DriveFrame
```

- [ ] **Step 1: 写失败测试（math）**

```go
func TestArcadeMixNormalizes(t *testing.T) {
    l, r := ArcadeMix(100, 100)
    if l != 100 || r != 0 { t.Fatalf("got %d,%d", l, r) }
    l, r = ArcadeMix(50, 100)
    if l != 100 || r != -33 { t.Fatalf("got %d,%d", l, r) }
}

func TestAckermannMix(t *testing.T) {
    if l, r := AckermannMix(100, 50); l != 100 || r != 50 { t.Fatalf("got %d,%d", l, r) }
    if l, r := AckermannMix(-100, 50); l != -100 || r != -50 { t.Fatalf("got %d,%d", l, r) }
    if l, r := AckermannMix(100, -100); l != 0 || r != 100 { t.Fatalf("got %d,%d", l, r) }
}

func TestTurnPulseNs(t *testing.T) {
    cfg := ServoConfig{MinPulseNs: 1_166_666, MidPulseNs: 1_500_000, MaxPulseNs: 1_833_333, TrimNs: 50_000}
    if got := TurnPulseNs(-100, cfg); got != 1_166_666 { t.Fatalf("min %d", got) }
    if got := TurnPulseNs(100, cfg); got != 1_833_333 { t.Fatalf("max %d", got) }
    if got := TurnPulseNs(0, cfg); got != 1_550_000 { t.Fatalf("center %d", got) }
}
```

- [ ] **Step 2: 运行并确认失败**

Run: `go test ./firmware/internal/control`
Expected: FAIL，`undefined: ArcadeMix`。

- [ ] **Step 3: 实现 math.go**

`ArcadeMix`：`left=throttle+turn`、`right=throttle-turn`，若 `max(abs)>100` 按 `v*100/max` 同步缩放；`AckermannMix` 按设计内侧减速；`TankMix` 返回反向轮速；`TurnPulseNs` 用**分段线性**：中位锚定 `MidPulseNs+TrimNs`，两端分别锚定 `MinPulseNs`/`MaxPulseNs`（spec §8.3；不要用“全局线性后加 trim”，否则端点会偏 50µs），最后 clamp 到 `MinPulseNs..MaxPulseNs`；`Clamp100` 夹到 [-100,100]。

- [ ] **Step 4: 写失败测试（PID）**

```go
func TestPIDComputeError(t *testing.T) {
    p := NewPID(300, 0, 0, 100000)
    if got := p.ComputeError(200); got != 60000 { t.Fatalf("got %d", got) }
    p.Reset()
    if got := p.ComputeError(-200); got != -60000 { t.Fatalf("got %d", got) }
}
func TestPIDIntegralClamp(t *testing.T) {
    p := NewPID(0, 1, 0, 1000)
    for i := 0; i < 10; i++ { p.ComputeError(1000) }
    if got := p.ComputeError(0); got != 1000 { t.Fatalf("clamp got %d", got) }
}
```

- [ ] **Step 5: 实现 pid.go 与 types.go**

`ComputeError` 用 `Kp*err + Ki*integral + Kd*(err-prevError)`；积分夹到 ±MaxIntegral；`Reset` 清 integral/prevError。`SetPID` 更新 Kp/Ki/Kd 并 Reset。`NewState` 设置 `Mode=cfg.DefaultMode`、`PID=NewPID(TrackerKp,TrackerKi,TrackerKd,TrackerMaxIntegral)`、`TelemetryEnabled=true`、`Safety` 未 armed、`Level=0`、`Avoid` 零值。

- [ ] **Step 6: 运行测试**

Run: `go test ./firmware/internal/control`
Expected: PASS。

- [ ] **Step 7: Commit**

```bash
git add firmware/internal/control
git commit -m "feat(control): add types, mixing math, and PID"
```

---

### Task 5: control 循迹、安全状态机、权限

**Files:**
- Create: `firmware/internal/control/line.go`
- Create: `firmware/internal/control/tracker.go`
- Create: `firmware/internal/control/safety.go`
- Test: `firmware/internal/control/line_test.go`
- Test: `firmware/internal/control/safety_test.go`

**Interfaces (Produces):**

```go
func LineError(pins [5]bool, order LineOrder) (err int32, active int)
func UpdateLine(st *LineState, pins [5]bool, order LineOrder, nowMs int64) (err int32, active bool, lostMs int64)
func TrackerTurn(err int32, level int16, pid *PID, cfg Config) int16
func UpdateSafety(st *State, in Inputs, cfg Config, nowMs int64)
func Stop(st *State, nowMs int64)
func SetMode(st *State, cfg Config, mode Mode, nowMs int64)
func HostAllows(st *State, p HostPermission) bool
func ApplySafety(st *State, f DriveFrame) DriveFrame
```

- [ ] **Step 1: 写失败测试（line/tracker）**

```go
func TestLineErrorOrders(t *testing.T) {
    left := [5]bool{true, false, false, false, false}
    if e, a := LineError(left, LineTracking1Leftmost); e != -200 || a != 1 { t.Fatalf("leftmost %d/%d", e, a) }
    if e, _ := LineError(left, LineTracking1Rightmost); e != 200 { t.Fatalf("rightmost %d", e) }
    right := [5]bool{false, false, false, false, true}
    if e, _ := LineError(right, LineTracking1Leftmost); e != 200 { t.Fatalf("right %d", e) }
}

func TestLostLineKeepsLastSign(t *testing.T) {
    var st LineState
    // 先看到线在右（+200），再全白
    UpdateLine(&st, [5]bool{false,false,false,false,true}, LineTracking1Leftmost, 0)
    err, active, _ := UpdateLine(&st, [5]bool{}, LineTracking1Leftmost, 10)
    if active || err != 300 { t.Fatalf("lost err=%d active=%v", err, active) }
}

func TestTrackerTurnSign(t *testing.T) {
    p := NewPID(300, 0, 0, 100000)
    cfg := Config{TrackerKp: 300, TrackerKd: 0}
    if got := TrackerTurn(-200, 50, &p, cfg); got >= 0 { t.Fatalf("line-left turn=%d", got) }
}
```

- [ ] **Step 2: 实现 line.go/tracker.go**

权重：默认 `Tracking1Leftmost` 为 `[-200,-100,0,100,200]`，`Reversed` 取反；输入是**逻辑有效**（`true` = 检测到线；硬件层取反低有效 GPIO）；多路取平均。`UpdateLine` 无线时置 `Lost=true`、记录 `LostSinceMs`，返回 `LastError` 符号外推 `±300`；有线时更新 `LastError`、清 lost。`TrackerTurn`：`raw=pid.ComputeError(err)/1000`，`maxTurn=clamp(level*2,30,100)`，再 clamp 到 `±maxTurn`。

- [ ] **Step 3: 写失败测试（safety/permissions）**

```go
func TestPS2LossDisarms(t *testing.T) {
    cfg := Config{MaxLevel: 90, StopOnLinkLoss: true}
    st := NewState(cfg)
    st.PS2EverConnected = true
    st.Armed = true
    in := Inputs{PS2: PS2Input{Attempted: true, Present: false}}
    for i := 0; i < 3; i++ { UpdateSafety(&st, in, cfg, int64(i*50)) }
    if st.Armed || !st.Safety.Failsafe || st.Safety.Reason != FailsafePS2Lost { t.Fatalf("state=%+v", st.Safety) }
}

func TestBootNoPS2IsNotFailsafe(t *testing.T) {
    cfg := Config{MaxLevel: 90}
    st := NewState(cfg)
    in := Inputs{PS2: PS2Input{Attempted: true, Present: false}}
    for i := 0; i < 3; i++ { UpdateSafety(&st, in, cfg, int64(i*50)) }
    if st.Safety.Failsafe || st.Armed { t.Fatalf("state=%+v", st.Safety) }
}

func TestHostAllows(t *testing.T) {
    st := NewState(Config{MaxLevel: 90})
    if !HostAllows(&st, PermRead) || !HostAllows(&st, PermStop) { t.Fatal("read/stop") }
    if HostAllows(&st, PermDrive) { t.Fatal("drive disarmed") }
    st.Armed = true
    if HostAllows(&st, PermTune) { t.Fatal("tune armed") }
    st.Mode = ModeLink
    if !HostAllows(&st, PermDrive) || !HostAllows(&st, PermTune) { t.Fatal("link") }
}
```

- [ ] **Step 4: 实现 safety.go**

规则：`UpdateSafety` 在 `ModeLink` 中忽略 PS2，按 `max(Host.LastDriveMs, LinkStartMs)` 与 `LinkTimeoutMs` 判 LinkLost；非 Link 时 `PS2.Attempted` 更新失败计数，连续 3 次且 `PS2EverConnected` 才置 `FailsafePS2Lost` 并 disarm；成功读取清计数/PS2Lost，但不自动 arm。`Stop` 置 `Armed=false`、`Failsafe=true`、`Reason=FailsafeDisarmed`。`SetMode` 对非法/不允许模式回 Manual；重置 PID/Line/Avoid、停 `Armed=false`（Link 进入/退出规则）；进入 Link 清 PS2Lost、清 `Failsafe`（`Reason=None`）、记录 `LinkStartMs`，但仍保持 disarmed 等主机 `SetReady(true)`；退出 Link 保持 disarm。`HostAllows` 按 §10.4 表。`ApplySafety` 在 `!Armed || Failsafe` 时把 `Left/Right/Throttle/Turn/Steering` 清零、`SonarAngle=90`。

- [ ] **Step 5: 运行测试**

Run: `go test ./firmware/internal/control`
Expected: PASS。

- [ ] **Step 6: Commit**

```bash
git add firmware/internal/control
git commit -m "feat(control): add line tracking, safety, and host permissions"
```

---

### Task 6: control 避障 FSM

**Files:**
- Create: `firmware/internal/control/avoid.go`
- Test: `firmware/internal/control/avoid_test.go`

**Interfaces (Produces):**

```go
// AvoidPhase / AvoidState 已在 Task 4 的 types.go 定义
type AvoidInput struct { NowMs int64; DistMM int32; DistValid bool; IRLeft, IRRight bool; YawCentiDeg int32; IMUOK, Armed bool; CruiseThrottle int16; Config Config }
type AvoidOutput struct { Throttle, Turn, Left, Right, Steering int16; SonarAngle int16; Avoiding bool }

func ResetAvoid(st *AvoidState)
func UpdateAvoid(st *AvoidState, in AvoidInput) AvoidOutput
```

- [ ] **Step 1: 写失败测试（扫描顺序 + 时间兜底 + disarm）**

```go
func TestAvoidScanAndTurn(t *testing.T) {
    cfg := Config{ObstacleDistThresholdMM: 350, ScanSettleMs: 250, AvoidCooldownMs: 300, TankTurnSpeedPct: 50, AvoidTurnMode: AvoidTurnTank, Turn45TimeoutMs: 2500, Turn90TimeoutMs: 3000, Turn180TimeoutMs: 4000}
    var st AvoidState
    in := AvoidInput{NowMs: 0, DistMM: 200, DistValid: true, Armed: true, CruiseThrottle: 50, Config: cfg}
    out := UpdateAvoid(&st, in)
    if st.Phase != AvoidStopping || out.Avoiding != true { t.Fatalf("phase=%d out=%+v", st.Phase, out) }
    in.NowMs = 100; in.DistValid = false
    out = UpdateAvoid(&st, in)
    if st.Phase != AvoidScanSet || out.SonarAngle != 180 { t.Fatalf("phase=%d angle=%d", st.Phase, out.SonarAngle) }
    in.NowMs = 350
    UpdateAvoid(&st, in) // ScanSet -> ScanSettle
    if st.Phase != AvoidScanSettle { t.Fatalf("phase=%d", st.Phase) }
    in.NowMs = 600
    UpdateAvoid(&st, in) // ScanSettle -> ScanSample
    if st.Dists[0] != 999 { t.Fatalf("dist=%d", st.Dists[0]) }
}

func TestAvoidTurnTimeFallback(t *testing.T) {
    cfg := Config{AvoidTurnMode: AvoidTurnTank, TankTurnSpeedPct: 50, Turn90TimeoutMs: 3000, AvoidCooldownMs: 300}
    st := AvoidState{Phase: AvoidTurn, TurnLeft: true, TargetCentiDeg: 9000, TurnTimeoutMs: 3000, PhaseStartMs: 0}
    out := UpdateAvoid(&st, AvoidInput{NowMs: 3001, Armed: true, IMUOK: false, Config: cfg})
    if out.Left != 0 || out.Right != 0 { t.Fatalf("should stop at timeout: %+v", out) }
    if st.Phase != AvoidCooldown { t.Fatalf("phase=%d", st.Phase) }
}

func TestAvoidDisarmStopsTurn(t *testing.T) {
    st := AvoidState{Phase: AvoidTurn, PhaseStartMs: 0}
    out := UpdateAvoid(&st, AvoidInput{NowMs: 10, Armed: false, Config: Config{}})
    if st.Phase != AvoidIdle || out.Left != 0 || out.Right != 0 { t.Fatalf("phase=%d out=%+v", st.Phase, out) }
}
```

- [ ] **Step 2: 实现 avoid.go**

扫描角度 `[180,135,45,0]`，中心 90；Stopping 100ms；ScanSettle `ScanSettleMs`；每角有效距离否则 999；Choose 融合 IR（左 IR 清 0/1，右 IR 清 2/3）；全 < 阈值 → 180°，否则选最大；45° 与最优差 ≤ `AvoidPrefer45HysteresisMM` 优先 45°；Tank 用 `TankMix`，Arc 用 `AckermannMix(ArcTurnThrottlePct, ±100)`；yaw 用 `(YawCentiDeg-StartYaw)*YawSign` 与 `TargetCentiDeg`，`IMUOK=false` 只用时间；`Armed=false` 立即 `ResetAvoid` 并输出 0；Cooldown 后回 Idle。

- [ ] **Step 3: 运行测试**

Run: `go test ./firmware/internal/control -run TestAvoid -v`
Expected: PASS。

- [ ] **Step 4: Commit**

```bash
git add firmware/internal/control
git commit -m "feat(control): add non-blocking obstacle avoidance FSM"
```

---

### Task 7: control 模式仲裁与 `Update`

**Files:**
- Create: `firmware/internal/control/mode.go`
- Create: `firmware/internal/control/manual.go`
- Create: `firmware/internal/control/link.go`
- Test: `firmware/internal/control/mode_test.go`

**Interfaces (Produces):**

```go
func Update(st *State, in Inputs, cfg Config, nowMs int64) DriveFrame
```

- [ ] **Step 1: 写失败测试（Manual 缩放、Tracker 符号、Safety 门）**

```go
func TestManualLevelAndTurn(t *testing.T) {
    cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90, SteeringGainPct: 100, IRThrottleLimit: 30, Servo: ServoConfig{}}
    st := NewState(cfg)
    st.Armed = true
    in := Inputs{PS2: PS2Input{Attempted: true, Present: true, RY: 90, LX: 100, LY: 0}, NowMs: 0}
    st.Level = 50
    f := Update(&st, in, cfg, 0)
    if f.Throttle != 45 || f.Turn != 100 { t.Fatalf("throttle=%d turn=%d", f.Throttle, f.Turn) }
}

func TestTrackerLineLeftTurnsLeft(t *testing.T) {
    cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90, TrackerKp: 300, TrackerKd: 0, TrackerLostLineMs: 200, LostLinePolicy: LostLineSearchThenStop}
    st := NewState(cfg)
    st.Mode = ModeTracker; st.Armed = true; st.Level = 50
    in := Inputs{NowMs: 0, Line: [5]bool{true,false,false,false,false}, PS2: PS2Input{Attempted:true, Present:true}}
    f := Update(&st, in, cfg, 0)
    if f.Turn >= 0 { t.Fatalf("turn=%d", f.Turn) }
}

func TestSafetyGate(t *testing.T) {
    st := NewState(Config{MaxLevel: 90})
    f := ApplySafety(&st, DriveFrame{Left: 80, Right: 80, Throttle: 80, Steering: 50})
    if f.Left != 0 || f.Right != 0 || f.Throttle != 0 || f.Steering != 0 { t.Fatalf("%+v", f) }
}
```

- [ ] **Step 2: 实现 mode.go/manual.go/link.go**

`Update` 顺序：`UpdateSafety` → 处理 PS2 按钮/模式/level → 按模式产出 frame → `ApplySafety`。每个模式必须显式设置 `SonarAngle`：不改变用 `-1`，Manual 用 LY 映射，Tracker/Auto 用 90/扫描角。按钮：非 Link 时 L1/L2/Square 切 Manual/Tracker/Auto（Auto 需 `AllowAuto`；切模式一律 disarm），START 切换 armed（**置 armed=true 时清 Failsafe/Reason，包括 LinkLost/PS2Lost**），SELECT 停车，Triangle/Cross ±10 level，R1/R2 清零；Link 时 L1/L2/Square 退出 Link，**SELECT 急停并退出 Link/disarm**，START 忽略。Manual：`throttle=RY*level/100`、`turn=LX*SteeringGainPct/100`（不再乘 level），IR 正向限 30，LY→声呐 0..180。Tracker：`UpdateLine`，丢线超 `TrackerLostLineMs` 按策略停车/继续；`TrackerTurn`；throttle=level。Auto：`UpdateAvoid`。Link：`Host.WheelSet` 用左右轮，否则 `Host.Throttle/Turn` 按车种混控；comm 锁存最后一条被接受的驱动并每拍回放，直到 500ms 超时/Stop/模式切换。

- [ ] **Step 3: 写失败测试（PS2 失联 + SELECT + Link）**

```go
func TestUpdateSafetyPS2LossStopsTracker(t *testing.T) {
    cfg := Config{Chassis: ChassisAckermann, MaxLevel: 90, StopOnLinkLoss: true}
    st := NewState(cfg); st.Mode = ModeTracker; st.Armed = true; st.PS2EverConnected = true; st.Level = 50
    in := Inputs{NowMs: 0, PS2: PS2Input{Attempted: true, Present: false}}
    for i := 0; i < 3; i++ { Update(&st, in, cfg, int64(i*50)) }
    f := Update(&st, Inputs{NowMs: 200, Line: [5]bool{true,false,false,false,false}, PS2: PS2Input{Attempted:true, Present:false}}, cfg, 200)
    if st.Armed || f.Left != 0 || f.Right != 0 { t.Fatalf("armed=%v frame=%+v", st.Armed, f) }
}

func TestUpdateSELECTStops(t *testing.T) {
    cfg := Config{MaxLevel: 90}
    st := NewState(cfg); st.Armed = true
    in := Inputs{NowMs: 0, PS2: PS2Input{Attempted: true, Present: true, Buttons: 0x0001}}
    Update(&st, in, cfg, 0)
    if st.Armed { t.Fatal("SELECT should disarm") }
}
```

- [ ] **Step 4: 运行测试并修正**

Run: `go test ./firmware/internal/control`
Expected: PASS。

- [ ] **Step 5: Commit**

```bash
git add firmware/internal/control
git commit -m "feat(control): add mode arbitration and Update entry point"
```

---

### Task 8: `pkg/protocol` 帧、CRC、命令、遥测

**Files:**
- Create: `pkg/protocol/frame.go`
- Create: `pkg/protocol/commands.go`
- Create: `pkg/protocol/telemetry.go`
- Test: `pkg/protocol/frame_test.go`

**Interfaces (Produces):**

```go
const (Sync0=0xAA; Sync1=0x55; Version=0x01; TypeReq=0x01; TypeRsp=0x02; TypeEvt=0x03; MaxPayload=32; MaxFrame=42)
func CRC8(data []byte) byte
type Frame struct { Type, Dev, Cmd, Seq, Len uint8; Payload [MaxPayload]byte }
func NewFrame(typ, dev, cmd, seq uint8, payload []byte) Frame
func Encode(f Frame, dst []byte) int
type Decoder struct { /* ... */ }
func NewDecoder() Decoder
func (d *Decoder) Feed(b byte) (Frame, bool)
type Telemetry struct { Mode, Flags uint8; Throttle, Turn int8; DistanceMM, IRMask, LineMask uint16; YawCenti, EncL, EncR int16 }
func EncodeTelemetry(t Telemetry, seq uint8) Frame
func DecodeTelemetry(f Frame) (Telemetry, bool)
```

Commands constants必须包含：`DevSystem/DevChassis/DevSteering/DevSonar/DevTracker/DevIMU`；`CmdSystemStop/Ping/Status/SetMode/SetReady/SetTelemetry/Reset`、`CmdChassisStop/Drive/Wheel/SetPID/SetLevel`、`CmdSteeringAngle/Pulse/Center`、`CmdSonarRead/SetServo`、`CmdTrackerRead`、`CmdIMUReadYaw/ResetYaw`、`CmdEvtTelemetry/Obstacle/ModeChanged/Error`；结果码 `ResultOK=0, ResultBadFrame=1, ResultUnknownCmd=2, ResultBadParam=3, ResultBusy=4, ResultNotArmed=5, ResultUnsupported=6`。

- [ ] **Step 1: 写失败测试（golden + 坏帧 + 遥测）**

```go
func TestCRC8Golden(t *testing.T) {
    if got := CRC8([]byte("123456789")); got != 0xF4 { t.Fatalf("crc=%02X", got) }
}

func TestEncodeGoldenPing(t *testing.T) {
    f := NewFrame(TypeReq, DevSystem, CmdSystemPing, 0x2A, nil)
    var buf [MaxFrame]byte
    n := Encode(f, buf[:])
    want := []byte{0xAA,0x55,0x01,0x01,0x00,0x01,0x2A,0x00,0x0C,0xED}
    if n != len(want) || string(buf[:n]) != string(want) { t.Fatalf("n=%d % X", n, buf[:n]) }
}

func TestDecoderBadCRCResync(t *testing.T) {
    d := NewDecoder()
    bad := []byte{0xAA,0x55,0x01,0x01,0x00,0x01,0x2A,0x00,0xFF,0xED, 0xAA,0x55,0x01,0x01,0x00,0x01,0x2A,0x00,0x0C,0xED}
    var got Frame; var ok bool
    for _, b := range bad { if got, ok = d.Feed(b); ok { break } }
    if !ok || got.Cmd != CmdSystemPing { t.Fatalf("ok=%v %+v", ok, got) }
}

func TestTelemetryRoundTrip(t *testing.T) {
    in := Telemetry{Mode: 2, Flags: 0x05, Throttle: 40, Turn: -20, DistanceMM: 1234, IRMask: 3, LineMask: 0x1F, YawCenti: -9000, EncL: 100, EncR: -100}
    out, ok := DecodeTelemetry(EncodeTelemetry(in, 7))
    if !ok || out != in { t.Fatalf("ok=%v out=%+v", ok, out) }
}
```

- [ ] **Step 2: 实现 frame.go/commands.go/telemetry.go**

帧布局按设计；`Encode` 容量不足返回 0；`Decoder` 逐字节状态机，VER 不符/LEN>32/CRC 错/TAIL 错都重置并继续找 `AA 55`；`NewFrame` 复制 payload；遥测 16 字节大端。

- [ ] **Step 3: 运行测试**

Run: `go test ./pkg/protocol`
Expected: PASS。

- [ ] **Step 4: Commit**

```bash
git add pkg/protocol
git commit -m "feat(protocol): add frame codec, CRC-8, commands, and telemetry"
```

---

### Task 9: `pkg/protocol` 固定环 Mailbox

**Files:**
- Create: `pkg/protocol/mailbox.go`
- Test: `pkg/protocol/mailbox_test.go`

**Interfaces (Produces):**

```go
type Mailbox struct { /* 8 slots, atomic head/tail, overflow */ }
func (m *Mailbox) Push(f Frame) bool
func (m *Mailbox) Pop() (Frame, bool)
func (m *Mailbox) Overflow() bool
func (m *Mailbox) ClearOverflow()
```

- [ ] **Step 1: 写失败测试**

```go
func TestMailboxFIFOAndOverflow(t *testing.T) {
    var m Mailbox
    for i := 0; i < 8; i++ { if !m.Push(Frame{Seq: uint8(i)}) { t.Fatalf("push %d", i) } }
    if m.Push(Frame{Seq: 99}) || !m.Overflow() { t.Fatal("expected overflow") }
    for i := 0; i < 8; i++ { f, ok := m.Pop(); if !ok || f.Seq != uint8(i) { t.Fatalf("pop %d %+v", i, f) } }
    if _, ok := m.Pop(); ok { t.Fatal("expected empty") }
}
```

- [ ] **Step 2: 实现**

8 槽环，`head`/`tail uint32`，`atomic.LoadUint32`/`StoreUint32`；`Push` 在满时置 `overflow=1` 返回 false；`Pop` 空返回 false；零值可用。

- [ ] **Step 3: 运行测试**

Run: `go test ./pkg/protocol`
Expected: PASS。

- [ ] **Step 4: Commit**

```bash
git add pkg/protocol/mailbox.go pkg/protocol/mailbox_test.go
git commit -m "feat(protocol): add single-producer single-consumer mailbox"
```

---

### Task 10: `firmware/internal/comm` 命令处理与权限

**Files:**
- Create: `firmware/internal/comm/commander.go`
- Test: `firmware/internal/comm/commander_test.go`

**Interfaces (Produces):**

```go
type ActionKind uint8
const (ActionNone ActionKind = iota; ActionSetLevel; ActionSetPID; ActionSteeringAngle; ActionSteeringPulse; ActionSteeringCenter; ActionSonarAngle; ActionResetYaw)
type Action struct { Kind ActionKind; A, B, C int32 }
type Reply struct { Valid bool; Frame protocol.Frame }
type Batch struct { Replies [4]Reply; ReplyN int; Actions [4]Action; ActionN int; Host control.HostInput }
type Handler struct { /* lastDriveMs */ }
func NewHandler() *Handler
func (h *Handler) HandleBatch(frames []protocol.Frame, st *control.State, cfg control.Config, nowMs int64) Batch
```

- [ ] **Step 1: 写失败测试（权限 + Link + Stop）**

```go
func cfg() control.Config { return control.Config{MaxLevel: 90, AllowLink: true} }

func TestStopAlwaysAccepted(t *testing.T) {
    st := control.NewState(cfg()); st.Armed = true
    h := NewHandler()
    b := h.HandleBatch([]protocol.Frame{protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemStop, 1, nil)}, &st, cfg(), 0)
    if b.ReplyN != 1 || b.Replies[0].Frame.Payload[0] != protocol.ResultOK { t.Fatalf("%+v", b) }
    if st.Armed { t.Fatal("stop should disarm") }
}

func TestDriveOnlyInLink(t *testing.T) {
    st := control.NewState(cfg()); st.Armed = true; st.Mode = control.ModeManual
    h := NewHandler()
    b := h.HandleBatch([]protocol.Frame{protocol.NewFrame(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisDrive, 2, []byte{50, 10})}, &st, cfg(), 0)
    if b.ReplyN != 1 || b.Replies[0].Frame.Payload[0] == protocol.ResultOK { t.Fatal("drive should be rejected outside Link") }
}

func TestLinkArmAndDrive(t *testing.T) {
    st := control.NewState(cfg())
    h := NewHandler()
    frames := []protocol.Frame{
        protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetMode, 1, []byte{byte(control.ModeLink)}),
        protocol.NewFrame(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetReady, 2, []byte{1}),
        protocol.NewFrame(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisDrive, 3, []byte{50, 10}),
    }
    b := h.HandleBatch(frames, &st, cfg(), 100)
    if st.Mode != control.ModeLink || !st.Armed || !b.Host.DriveSet || b.Host.Throttle != 50 || b.Host.Turn != 10 { t.Fatalf("st=%+v batch=%+v", st, b) }
}
```

- [ ] **Step 2: 实现 commander.go**

按设计 §10.4 权限表：`Stop` 永远、`SetReady(true)` 仅 Link（置 armed、清 LinkLost/Failsafe、`h.LastDriveMs=nowMs` 给 grace）、`Drive/Wheel` 仅 Link 且 armed、`PID/Level/舵机/Sonar/IMU` 仅 `!armed || Link`、`SetMode(0/1/2)` 仅 disarmed、`SetMode(Link)` 允许但需 `cfg.AllowLink` 并置 `h.LastDriveMs=nowMs`；`Auto` 需 `cfg.AllowAuto`，否则回 `ResultUnsupported`。构造响应：`Payload[0]=Result*`，回填 `Seq`；`GetStatus` 返回 `{mode, armed, level, flags}`；解析整数用 `int16` 大端；长度不足回 `ResultBadParam`。`Action` 供 app 执行舵机/声呐/ResetYaw。每次 Drive/Wheel 设 `h.LastDriveMs=nowMs`；`Batch.Host.LastDriveMs` **始终**回填 `h.LastDriveMs`（即使本批无 drive）。armed Link 期间 Handler 锁存最后一条被接受的驱动并每拍回填 `DriveSet/WheelSet` 与原值，Stop/SetReady/模式切换/退出 Link 清锁存；app 每拍把 `Batch.Host` 放入 `control.Inputs.Host`，Link 超时才不会误判。

- [ ] **Step 3: 运行测试**

Run: `go test ./firmware/internal/comm`
Expected: PASS。

- [ ] **Step 4: Commit**

```bash
git add firmware/internal/comm
git commit -m "feat(comm): add protocol command permissions and handler"
```

---

### Task 11: `firmware/internal/board` 与 compilecheck

**Files:**
- Create: `firmware/internal/board/board.go`
- Create: `firmware/internal/board/jtag.go`
- Create: `firmware/compilecheck/main.go`（临时编译检查 app）
- Create: `firmware/compilecheck/README.md`

**Interfaces (Produces):**

```go
type Pins struct { UART *machine.UART; LED machine.Pin; PWMA, PWMB, AIN1, AIN2, BIN1, BIN2 machine.Pin; EncLA, EncLB, EncRA, EncRB machine.Pin; Trig, Echo machine.Pin; IRLeft, IRRight machine.Pin; PS2CLK, PS2SEL, PS2CMD, PS2DAT machine.Pin; Tracking1..Tracking5 machine.Pin; I2CSCL, I2CSDA machine.Pin }
var Akeman = Pins{ /* PC1 tracking5 */ }
var Arcade = Pins{ /* PC14 tracking5 */ }
var MotorPWMTimer = machine.TIM4
func DisableJTAG()
```

- [ ] **Step 1: 实现 board.go/jtag.go**

从旧 `pkg/board` 复制引脚值，`DisableJTAG` 从旧 `pkg/tool` 迁入；只导入 `machine`/`runtime/volatile`/`unsafe`。

- [ ] **Step 2: 实现 compilecheck**

`firmware/compilecheck/main.go`：`package main`，`func main(){}`，blank import `firmware/internal/board`。README 说明“仅编译检查，不烧录”。

- [ ] **Step 3: 编译检查**

Run: `tinygo build -target=bluepill -size short -o /tmp/compilecheck.elf ./firmware/compilecheck`
Expected: exit 0。

- [ ] **Step 4: Commit**

```bash
git add firmware/internal/board firmware/compilecheck
git commit -m "feat(board): add internal pin map and compilecheck app"
```

---

### Task 12: drivers motor/tracking/encoder/dwt

**Files:**
- Create: `firmware/internal/drivers/motor/l298n.go`（可带 controller.go/spec.go）
- Create: `firmware/internal/drivers/tracking/track.go`
- Create: `firmware/internal/drivers/encoder/hardware.go`（及 optical/software）
- Create: `firmware/internal/drivers/dwt/dwt.go`（及 coldstart）
- Modify: `firmware/compilecheck/main.go`（blank import 四个包）

**Interfaces (Produces):**

```go
// motor
func NewL298N(pwm machine.TIM, enA, enB, in1, in2, in3, in4 machine.Pin) *L298N
func (m *L298N) SetSpeed(left, right int16)
func (m *L298N) Stop()
// tracking
func NewTracker(pins ...machine.Pin) *Tracker
func (t *Tracker) Read() [5]bool
func (t *Tracker) GetPinState() string
// encoder
func NewHardwareEncoder(timer int, pinA, pinB machine.Pin) *HardwareEncoder
func (e *HardwareEncoder) Get() int32
func (e *HardwareEncoder) GetTotal() int32
// dwt
func Enable() bool; func IsEnabled() bool; func Get() uint32; func CyclesToNanos(uint32) uint64; func CyclesToMicros(uint32) uint32; func DelayNs(uint32); func DelayUs(uint32)
```

- [ ] **Step 1: 实现 motor**

删除 `uint16(speed)==0xFFFF` 哨兵；`SetSingleMotor` 只按 `speed>0/<0/0` 处理，clamp [-100,100]；缓存 `pwm.Top()`；`SetSpeed` 调左右。若保留 `Controller/Spec`，PID 用 `firmware/internal/control` 的 `PID`。

- [ ] **Step 2: 实现 tracking/encoder/dwt**

`Tracker.Read()` 返回 5 路**原始电平**；`hardware.ReadInputs` 把它取反为逻辑有效（`Line[i] = !raw[i]`，true=检测到线）再交给 control。`GetPinState` 用 `pkg/textfmt`。编码器 `Get()` 返回 delta、`GetTotal()` 累加。DWT 从旧包迁入，保留冷启动修复。

- [ ] **Step 3: 编译检查**

Run: `tinygo build -target=bluepill -size short -o /tmp/compilecheck.elf ./firmware/compilecheck`
Expected: exit 0。

- [ ] **Step 4: Commit**

```bash
git add firmware/internal/drivers firmware/compilecheck/main.go
git commit -m "feat(drivers): add motor, tracking, encoder, and dwt internals"
```

---

### Task 13: drivers ps2/ultrasonic/mpu6050

**Files:**
- Create: `firmware/internal/drivers/ps2/playstation.go`
- Create: `firmware/internal/drivers/ultrasonic/hcsr04.go`
- Create: `firmware/internal/drivers/mpu6050/mpu6050.go`、`quaternion.go`（如需）
- Modify: `firmware/compilecheck/main.go`

**Interfaces (Produces):**

```go
// ps2
func NewPlayStation(clk, att, cmd, dat machine.Pin) *PlayStation
func (p *PlayStation) ConfigGamepad(pressures, rumble bool) int
func (p *PlayStation) ReadGamepadFast() bool
func (p *PlayStation) Reconfigure() int
func (p *PlayStation) Button(button uint16) bool
func (p *PlayStation) ButtonPressed(button uint16) bool
func (p *PlayStation) GetStick(button byte) int16
// ultrasonic
func Register(trigger, echo machine.Pin)
func Trigger()
func Take() (mm int32, ok bool)
// mpu6050
func New(bus drivers.I2C) (*Dev, error)
func (d *Dev) SetYawAxis(axis uint8, sign int32)
func (d *Dev) Calibrate()
func (d *Dev) Update() (yawDeg, ax, ay, az, gx, gy, gz int32)
func (d *Dev) GetYawCentiDeg() int32
func (d *Dev) ResetYaw()
func (d *Dev) Healthy() bool
```

- [ ] **Step 1: 实现 ps2**

`ReadGamepadFast` 只发一次 0x42 读取、不调用 `reconfig_gamepad`；失败立即 false；`Reconfigure` 执行握手/配置；`GetStick` 保持 ±90 映射并注释。`Button`/`ButtonPressed` 语义同旧驱动。

- [ ] **Step 2: 实现 ultrasonic/mpu6050**

`Take` 用 `atomic.Swap(hasNewData,0)`，返回 mm 与 ok；`Trigger` 保持 2µs/10µs 脉冲。MPU `New` 返回 Configure 错误；`Healthy` 在成功 Read 后 true；yaw 用 int64 累加器，`GetYawCentiDeg` 返回 int32；`Calibrate` 不打印。

- [ ] **Step 3: 编译检查**

Run: `tinygo build -target=bluepill -size short -o /tmp/compilecheck.elf ./firmware/compilecheck`
Expected: exit 0。

- [ ] **Step 4: Commit**

```bash
git add firmware/internal/drivers firmware/compilecheck/main.go
git commit -m "feat(drivers): add PS2 fast read, sonar take, and healthy MPU driver"
```

---

### Task 14: drivers servo/oled + 纯 framebuffer

**Files:**
- Create: `firmware/internal/drivers/servo/servo.go`
- Create: `firmware/internal/drivers/oled/fb/fb.go`（纯包）
- Create: `firmware/internal/drivers/oled/device.go`（machine/I2C）
- Create: `firmware/internal/drivers/oled/font.go`
- Test: `firmware/internal/drivers/oled/fb/fb_test.go`
- Modify: `firmware/compilecheck/main.go`

**Interfaces (Produces):**

```go
// servo
func New(dev *pca9685.Dev) *Controller
func (c *Controller) SetPulse(channel uint8, pulseNs int32)
func (c *Controller) SetAngle(channel uint8, angle int)
func (c *Controller) SetFromStick(channel uint8, stick int16)
// fb
const Width=128; Height=64; Pages=8; BufLen=1024
type Buffer struct { /* pix [1024]byte; dirty [8]bool */ }
func (b *Buffer) Clear()
func (b *Buffer) SetPixel(x, y int16, on bool)
func (b *Buffer) ShowLine(row int, text string)
func (b *Buffer) ShowLineBytes(row int, text []byte)
func (b *Buffer) MarkAllDirty()
func (b *Buffer) Page(page int) []byte
func (b *Buffer) Dirty(page int) bool
func (b *Buffer) ClearDirty(page int)
// oled
type I2C interface { Tx(addr uint16, w, r []byte) error }
func New(i2c I2C, addr uint8) *Device
func (d *Device) Init() error
func (d *Device) Buffer() *fb.Buffer
func (d *Device) FlushPage(page int) bool
```

- [ ] **Step 1: 写失败测试（fb 布局/裁剪/dirty）**

```go
func TestPageLayout(t *testing.T) {
    var b fb.Buffer
    b.SetPixel(0, 0, true)
    b.SetPixel(127, 63, true)
    if b.Page(0)[0] != 0x01 { t.Fatalf("p0=%02X", b.Page(0)[0]) }
    if b.Page(7)[127] != 0x80 { t.Fatalf("p7=%02X", b.Page(7)[127]) }
    if !b.Dirty(0) || !b.Dirty(7) { t.Fatal("dirty") }
    b.ClearDirty(0)
    if b.Dirty(0) { t.Fatal("clear dirty") }
}

func TestShowLineClips(t *testing.T) {
    var b fb.Buffer
    b.ShowLine(0, "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789")
    if len(b.Page(0)) != 128 { t.Fatalf("len=%d", len(b.Page(0))) }
}
```

- [ ] **Step 2: 实现 fb**

显存 `page*128+x`，`bit=y&7`；`ShowLine` 5x7 字模、6px 步进、超宽截断；写像素置 dirty；`Page(page)` 返回 `b.pix[page*128:(page+1)*128]`（不分配）。

- [ ] **Step 3: 实现 device/servo**

`FlushPage` 分两次 I2C 事务：命令窗口 `[0x00,0xB0|page,0x00,0x10]`（4B）和数据窗口 `[0x40,128B]`（129B），合计 133 字节，均为栈数组；两次都成功才清 dirty，任一失败保留；`Init` 发 SSD1306 初始化命令并清屏，错误返回。Servo 用 `pulseToTick` clamp 到 Min/Max，加通道校验（>15 返回）。

- [ ] **Step 4: 运行纯测试 + 编译检查**

Run:
```bash
go test ./firmware/internal/drivers/oled/fb
tinygo build -target=bluepill -size short -o /tmp/compilecheck.elf ./firmware/compilecheck
```
Expected: 均 exit 0。

- [ ] **Step 5: Commit**

```bash
git add firmware/internal/drivers/oled firmware/internal/drivers/servo firmware/compilecheck/main.go
git commit -m "feat(display): add page-based OLED framebuffer and servo driver"
```

---

### Task 15: Arcade 固件重写

**Files:**
- Delete: `firmware/arcade/car.go`
- Create/Modify: `firmware/arcade/main.go`、`config.go`、`hardware.go`、`ui.go`、`README.md`
- Create: `firmware/README.md`（两车构建/烧录/差异）
- Test: build + size

**Interfaces:**
- Consumes: `control`、`comm`、`protocol`、`textfmt`、`board.Arcade`、内部驱动。
- Produces: 单 10ms 循环的 Arcade 固件；`firmware/arcade` 构建路径。

- [ ] **Step 1: 写 config.go**

`var cfg = control.Config{DefaultMode: control.ModeTracker, Chassis: control.ChassisArcade, AllowAuto: false, AllowLink: true, HasSteeringServo: false, HasIMU: false, MaxLevel: 90, SteeringGainPct: 100, IRThrottleLimit: 30, ObstacleDistThresholdMM: 350, SonarValidWindowMs: 150, TrackerKp: 300, TrackerKi: 0, TrackerKd: 0, TrackerMaxIntegral: 100000, TrackerLostLineMs: 200, LostLinePolicy: control.LostLineSearchThenStop, LineOrder: control.LineTracking1Leftmost, StopOnLinkLoss: true, LinkTimeoutMs: 500}`；`pins = board.Arcade`。

- [ ] **Step 2: 写 hardware.go**

构造 UART/LED/PS2/田字电机/超声/PCA9685/OLED/循迹；实现：
```go
func newHardware() *hardware
func (h *hardware) ReadInputs(tick uint32, nowMs int64) control.Inputs
func (h *hardware) ApplyDrive(st *control.State, f control.DriveFrame)
func (h *hardware) SendTelemetry(st *control.State, seq uint8)
func (h *hardware) ServiceDisplay(nowMs int64, st *control.State)
```
`ReadInputs`：50ms PS2 `ReadGamepadFast`（`Attempted=true`）、50ms 超声 `Take`+`Trigger`、10ms 循迹（`raw := tracker.Read(); Line[i] = !raw[i]`）、100ms 编码器（可 0）、无 IR/IMU。硬件层保存 `sonarLastMM/sonarLastMs`：`Take` ok 时更新；每拍 `SonarValid = lastMs>0 && now-lastMs<=150`，无效时 `SonarMM=-1`。`ApplyDrive`：`st.Armed && !st.Safety.Failsafe` 才 `motor.SetSpeed(f.Left,f.Right)`，否则 `Stop`；`f.SonarAngle>=0` 时 `servo.SetAngle`；无转向舵机。`SendTelemetry` 用 `protocol.EncodeTelemetry` + `uart.Write`。`ServiceDisplay` 250ms 调 `ui.Draw(b *fb.Buffer, st *control.State)` + `MarkAllDirty`，20ms `FlushPage` 下一页。

- [ ] **Step 3: 写 main.go**

`init`：`board.DisableJTAG`、UART 115200、LED；`main`：启动闪、DWT、`newHardware`、PS2 `ConfigGamepad`（失败继续）、`st := control.NewState(cfg)`、`mailbox`、`comm.NewHandler`、`go uartReceiverTask`（只 `Decoder.Feed`+`mailbox.Push`）、10ms ticker。每拍：drain ≤4 帧 → `handler.HandleBatch` → 设置 `in.Host` → `control.Update` → `ApplyDrive` → 100ms telemetry → display。`ApplyDrive` 后再执行 batch.Actions（舵机/声呐/ResetYaw）。UART 写只在主循环。

- [ ] **Step 4: 写 ui.go**

实现 `func Draw(b *fb.Buffer, st *control.State)`；8 行：模式/armed/PS2、距离/IR、油门/转向、level/循迹脚、PID err、编码器、版本/错误；用 `b.ShowLine`，不直接 I2C。

- [ ] **Step 5: 构建与尺寸**

Run:
```bash
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade
grep -R "github.com/zombie-k/tinygo/pkg/\(ioctrl\|display\|device\)\|github.com/zombie-k/tinygo/sensor/" firmware/arcade || true
```
Expected: build exit 0；grep 无输出；Flash ≤63,000、RAM ≤12KB。

- [ ] **Step 6: Commit**

```bash
git add firmware/arcade
git commit -m "feat(arcade): rewrite on internal control loop and protocol"
```

---

### Task 16: AkeMan 固件重写

**Files:**
- Delete: `firmware/akeman/car.go`、旧模块文件（`main.go` 重写；保留 `_bak` 到 `legacy/akeman-bak`）
- Create/Modify: `firmware/akeman/main.go`、`config.go`、`hardware.go`、`ui.go`、`README.md`
- Test: build + size + grep

**Interfaces:**
- Consumes: 同 Task 15，另加 `board.Akeman`、MPU/IR/编码器/转向舵机/超声波舵机。
- Produces: 单 10ms 循环的 AkeMan 固件。

- [ ] **Step 1: 写 config.go**

`cfg = control.Config{DefaultMode: control.ModeManual, Chassis: control.ChassisAckermann, AllowAuto: true, AllowLink: true, HasSteeringServo: true, HasIMU: true, MaxLevel: 90, SteeringGainPct: 100, Servo: control.ServoConfig{MinPulseNs:1_166_666, MidPulseNs:1_500_000, MaxPulseNs:1_833_333, TrimNs:50_000}, IRThrottleLimit:30, ObstacleDistThresholdMM:350, SonarValidWindowMs:150, ScanSettleMs:250, AvoidCooldownMs:300, AvoidPrefer45HysteresisMM:100, AvoidTurnMode:control.AvoidTurnTank, TankTurnSpeedPct:50, ArcTurnThrottlePct:60, Turn45TimeoutMs:2500, Turn90TimeoutMs:3000, Turn180TimeoutMs:4000, TurnToleranceCentiDeg:500, YawSign:1, TrackerKp:300, TrackerKi:0, TrackerKd:800, TrackerMaxIntegral:100000, TrackerLostLineMs:200, LostLinePolicy:control.LostLineSearchThenStop, LineOrder:control.LineTracking1Leftmost, StopOnLinkLoss:true, LinkTimeoutMs:500}`；`pins = board.Akeman`。

- [ ] **Step 2: 写 hardware.go**

构造 UART/LED/PS2/L298N/PCA9685/MPU/OLED/循迹/超声/IR/编码器；`ReadInputs` 增加 20ms MPU `Update`（失败 `IMUOK=false`）、50ms IR `!pin.Get()`、100ms 编码器；循迹 `raw := tracker.Read(); Line[i] = !raw[i]`（逻辑有效）；超声同样维护 `sonarLastMM/sonarLastMs`，`SonarValid` 用 150ms 窗口。`ApplyDrive` 增加 `f.Steering`→`servo.SetPulse(control.TurnPulseNs(...))`，`f.SonarAngle`→ch1，`st.Armed && !Failsafe` 才写；`SendTelemetry`/`ServiceDisplay` 同 Task 15。

- [ ] **Step 3: 写 main.go**

同 Task 15 循环；启动 MPU 校准（仅 Healthy 时，提示后 2s），无 MPU 继续；batch Actions 包含舵机/声呐/IMU ResetYaw；模式 Auto 显示 avoiding 标志。

- [ ] **Step 4: 写 ui.go**

实现 `func Draw(b *fb.Buffer, st *control.State)`；8 行：AkeMan 模式/armed/链路、距离/IR、油门/转向/yaw、level/循迹、err/raw、编码器、版本/错误；显示 `AvoidPhase`。

- [ ] **Step 5: 构建与尺寸**

Run:
```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
grep -R "github.com/zombie-k/tinygo/pkg/\(ioctrl\|oleddma\|i2cbus\|display\|device\)\|github.com/zombie-k/tinygo/sensor/" firmware/akeman || true
```
Expected: build exit 0；grep 无输出；Flash ≤63,000、RAM ≤12KB。

- [ ] **Step 6: Commit**

```bash
git add firmware/akeman
git commit -m "feat(akeman): rewrite on internal control loop, safety, and protocol"
```

---

### Task 17: 上位机 ioctl/pi4b/gui/gamepad

**Files:**
- Modify: `host/ioctl/cmd.go`
- Modify: `host/pi4b/main.go`
- Create: `host/gui/protocol.py`
- Create: `host/gui/test_protocol.py`
- Modify: `host/gamepad/joycon.go`
- Create: `host/README.md`

**Interfaces:**
- Consumes: `pkg/protocol`、`pkg/textfmt`。
- Produces: 可构建的 `host/ioctl`、`host/pi4b`、`host/gamepad`；可测试的 Python `protocol.py`。

- [ ] **Step 1: 重写 host/ioctl**

使用 `protocol.NewFrame`/`Encode`/`Decoder`；CLI 子命令：`stop`、`status`、`drive t r`、`wheel l r`、`mode manual|tracker|auto|link`、`arm 0|1`、`pid kp ki kd`、`level n`、`servo ch angle`、`sonar`、`ping`；`-port` 默认 `/dev/rfcomm0`。响应打印结果码。

- [ ] **Step 2: 重写 host/pi4b**

同帧；交互命令至少 `drive`、`stop`、`mode`、`arm`、`status`；保持 `/dev/serial0` 默认。

- [ ] **Step 3: 更新 host/gamepad 或归档**

把 `pkg/ioctrl` 帧替换为 `protocol.Frame/Encode`；若依赖无法满足，则 `git mv host/gamepad legacy/host/gamepad` 并在 `host/README.md` 说明。二选一必须在 commit message 说明。

- [ ] **Step 4: 写 Python protocol.py + 测试**

`protocol.py` 实现 `crc8`、`encode_frame`、`decode_frame`、`Telemetry` 解析；`test_protocol.py` 断言 golden `AA 55 01 01 00 01 2A 00 0C ED` 与遥测往返。Run:
```bash
python3 -m unittest discover -s host/gui -p 'test_*.py'
```

- [ ] **Step 5: 构建验证**

Run:
```bash
go build ./host/ioctl ./host/pi4b
go build ./host/gamepad || true
python3 -m py_compile host/gui/protocol.py
```
Expected: Go 构建 exit 0；Python 无输出。

- [ ] **Step 6: Commit**

```bash
git add host
git commit -m "feat(host): move CLI tools to the shared protocol"
```

---

### Task 18: `docs/analysis.md` 与 `docs/requirements.md`

**Files:**
- Create: `docs/README.md`
- Create: `docs/analysis.md`
- Create: `docs/requirements.md`
- Modify: `docs/archive/stm32-project/README.md`（标历史）

- [ ] **Step 1: 写 docs/README.md**

索引 canonical 六类文档 + `superpowers/` + `archive/`；声明新文档为唯一真相。

- [ ] **Step 2: 写 analysis.md**

必须包含：产品/入口图（`firmware/akeman`、`firmware/arcade`）、正式 vs legacy、逐包职责、当前 P0/P1/P2（引用设计 §1.2 的路径与现象）、修复映射表、风险与验证边界（未实车）。

- [ ] **Step 3: 写 requirements.md**

必须包含：范围/术语、两车画像、用例、硬件需求（HR-*）、功能需求（FR-BOOT/SAFE/MAN/TRK/AUTO/LINK/ACT/DISP/COMM/TELE/CFG）、非功能（NFR-TIM/RES/REL/MAINT/TEST）、接口（IF-PIN/I2C/UART/PS2）、状态机（模式/避障/安全）、配置默认表（复制设计 §8.8 的值）、验收标准、追溯矩阵（FR→代码路径/测试）、变更记录、开放问题（设计 §17 的实车确认项）。

- [ ] **Step 4: 校验**

Run:
```bash
grep -c 'FR-' docs/requirements.md
grep -c 'NFR-' docs/requirements.md
grep -n 'app/stm32' docs/analysis.md docs/requirements.md || true
```
Expected: FR/NFR 计数 > 0；无过期入口路径（历史说明可保留 `迁移前` 字样）。

- [ ] **Step 5: Commit**

```bash
git add docs
git commit -m "docs: add current-state analysis and requirements baseline"
```

---

### Task 19: `docs/implementation.md`、`protocol.md`、`hardware.md`、`verification.md`

**Files:**
- Create: `docs/implementation.md`
- Create: `docs/protocol.md`
- Create: `docs/hardware.md`
- Create: `docs/verification.md`

- [ ] **Step 1: 写 implementation.md**

必须包含：目录职责、启动顺序、10ms 循环时序表、输入→安全→控制→执行→通信→显示数据流、Manual/Tracker/Auto/Link 算法、避障 FSM、协议/comm 链路、OLED 页刷新、安全门、关键代码路径与“为什么”注释、调参指南（PID/trim/YawSign/threshold）、故障排查、如何新增模式/命令。

- [ ] **Step 2: 写 protocol.md**

帧表、CRC-8（poly/init/覆盖范围）、命令/结果码、遥测 16 字节布局、golden `AA 55 01 01 00 01 2A 00 0C ED`、请求/响应/事件时序、上位机命令映射、错误处理。

- [ ] **Step 3: 写 hardware.md**

两车引脚表（Akeman tracking5=PC1，Arcade=PC14）、I2C 地址/400kHz、UART 115200、电机 PWM TIM4、编码器 TIM3/TIM2、PS2 接线、超声、IR、循迹、供电、舵机脉宽/中位校准、常见故障（I2C 死锁、PS2 掉线、超声无回波、电源跌落）。

- [ ] **Step 4: 写 verification.md**

编译/测试命令、资源记录表、实车清单（设计 §13.3 的 14 项）、每项“通过/失败/现象/后续”，并注明当前未实车验证。

- [ ] **Step 5: 校验**

Run:
```bash
grep -n 'app/stm32\|host/ioctrl' docs/*.md || true
python3 - <<'PY'
# 校验文档中的 golden 帧与 Go 测试一致
assert 'AA 55 01 01 00 01 2A 00 0C ED' in open('docs/protocol.md').read()
PY
```
Expected: 无过期路径；Python 断言通过。

- [ ] **Step 6: Commit**

```bash
git add docs
git commit -m "docs: add implementation, protocol, hardware, and verification guides"
```

---

### Task 20: Claude Code 系统提示词与技能

**Files:**
- Modify: `CLAUDE.md`
- Modify: `AGENTS.md`
- Modify: `.claude/rules/stm32-firmware.md`
- Modify: `.claude/commands/build-cars.md`
- Create: `.claude/skills/stm32-tinygo-car/SKILL.md`
- Create: `.claude/skills/stm32-tinygo-car/references/pins.md`
- Create: `.claude/skills/stm32-tinygo-car/references/protocol.md`
- Create: `.claude/skills/stm32-tinygo-car/references/tuning.md`
- Create: `.claude/skills/stm32-tinygo-car/references/troubleshooting.md`

- [ ] **Step 1: 重写 CLAUDE.md**

短而可执行：项目定位、两车入口 `firmware/{akeman,arcade}`、依赖规则（`firmware/internal`、`pkg`、`legacy`）、构建/测试命令、安全门、显示/I2C、禁止事项（不导入 legacy、不在控制路径碰 I2C、不声称已调参）、验证流程、文档索引。

- [ ] **Step 2: 更新 AGENTS.md / rules / command**

AGENTS 指向 `firmware/*` 与 `docs/README.md`；rules 写纯包边界、单写者、安全门、I2C/显示、资源上限；command 写两车 build/flash/size。

- [ ] **Step 3: 创建 SKILL.md**

必须有 frontmatter：

```yaml
---
name: stm32-tinygo-car
description: Use when working on the STM32F103C8T6 TinyGo car firmware (firmware/akeman, firmware/arcade), including control logic, drivers, protocol, OLED, safety, tuning, or docs.
---
```

正文包含：何时使用、入口文件、构建/烧录、纯包测试、架构地图、安全门规则、常见故障、references 索引。References 从 docs 提炼，不复制整篇。

- [ ] **Step 4: 校验**

Run:
```bash
head -5 .claude/skills/stm32-tinygo-car/SKILL.md
grep -R 'app/stm32\|host/ioctrl' CLAUDE.md AGENTS.md .claude || true
```
Expected: frontmatter 含 `name`/`description`；无过期路径。

- [ ] **Step 5: Commit**

```bash
git add CLAUDE.md AGENTS.md .claude
git commit -m "docs: update Claude Code project prompt and stm32 skill"
```

---

### Task 21: 旧包迁入 legacy 并做最终验证

**Files:**
- Move: 旧 `pkg/{board,device,display,dwt,encoder,i2cbus,ioctrl,oleddma,pid,remote,servoctrl,tool}` → `legacy/pkg/`
- Move: 旧 `sensor/{motor,tracking,ultrasonic,mpu6050}` → `legacy/sensor/`
- Delete: `firmware/compilecheck`（最终由两车构建替代）
- Create: `scripts/build-cars.sh`、`scripts/test.sh`、`scripts/flash-akeman.sh`、`scripts/flash-arcade.sh`
- Modify: legacy 内部 import；`docs/verification.md`

**Interfaces:**
- Consumes: Task 15/16 已完成，两车不再导入旧包。
- Produces: 最终根目录结构；legacy 自包含。

- [ ] **Step 1: 确认两车不再导入旧包**

Run:
```bash
grep -R "github.com/zombie-k/tinygo/pkg/\(board\|device\|display\|dwt\|encoder\|i2cbus\|ioctrl\|oleddma\|pid\|remote\|servoctrl\|tool\)" firmware || true
grep -R "github.com/zombie-k/tinygo/sensor/" firmware || true
```
Expected: 两条均无输出。若有，先改对应 app。

- [ ] **Step 2: 迁移旧包**

```bash
for p in board device display dwt encoder i2cbus ioctrl oleddma pid remote servoctrl tool; do
  [ -d "pkg/$p" ] && git mv "pkg/$p" "legacy/pkg/$p"
done
for p in motor tracking ultrasonic mpu6050; do
  [ -d "sensor/$p" ] && git mv "sensor/$p" "legacy/sensor/$p"
done
rmdir sensor 2>/dev/null || true
git rm -r firmware/compilecheck
```

- [ ] **Step 3: 更新 legacy import**

```bash
grep -rl 'github.com/zombie-k/tinygo' legacy | while read -r f; do
  perl -pi -e '
    s#github.com/zombie-k/tinygo/pkg/(board|device|display|dwt|encoder|i2cbus|ioctrl|oleddma|pid|remote|servoctrl|tool)#github.com/zombie-k/tinygo/legacy/pkg/$1#g;
    s#github.com/zombie-k/tinygo/sensor/(motor|tracking|ultrasonic|mpu6050)#github.com/zombie-k/tinygo/legacy/sensor/$1#g;
  ' "$f"
done
```

- [ ] **Step 4: 创建 scripts**

`build-cars.sh`：依次执行两车 `tinygo build -target=bluepill -size short`；`test.sh`：`gofmt -l firmware pkg host`、纯包测试、`go build ./host/ioctl ./host/pi4b`、fb 测试；`flash-akeman.sh`/`flash-arcade.sh`：`tinygo flash -target=bluepill ./firmware/...`。全部 `chmod +x`。

- [ ] **Step 5: 最终格式/测试/构建**

Run:
```bash
gofmt -l firmware pkg host
go test ./firmware/internal/control ./firmware/internal/comm ./pkg/protocol ./pkg/textfmt
go test ./firmware/internal/drivers/oled/fb
go build ./host/ioctl ./host/pi4b
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade
```
Expected: `gofmt` 无输出；测试 PASS；host 构建 exit 0；两车 Flash ≤63,000、RAM ≤12KB。

- [ ] **Step 6: 根目录验收**

Run:
```bash
find . -maxdepth 1 -type d -not -name '.git' -not -name '.' | sort
grep -R "github.com/zombie-k/tinygo/legacy" firmware pkg host || true
```
Expected: 顶层为 `.claude .vscode docs firmware host legacy pkg scripts`（允许 `.idea` 本地未跟踪）；生产不导入 legacy。

- [ ] **Step 7: 更新 verification.md**

写入两车最终尺寸、测试命令结果、gofmt 结果、未实车项清单。

- [ ] **Step 8: Commit**

```bash
git add -A
git commit -m "refactor: archive old packages and finalize layered firmware layout"
```

---

## Plan Self-Review

- **Spec coverage:** 目录迁移（T1/T2/T21）、纯控制（T4-T7）、协议/comm（T8-T10）、驱动（T11-T14）、两车（T15/T16）、上位机（T17）、六类文档（T18/T19）、Claude 提示词（T20）、最终验证（T21）。
- **Step scan:** 每个纯逻辑任务先写测试、运行失败、实现、运行通过、提交；硬件任务用 `compilecheck` 或两车构建作为可检查结果；没有 TBD/“适当处理”步骤。
- **Type consistency:** `control.Config/State/Inputs/DriveFrame`、`protocol.Frame/Telemetry/Mailbox`、`comm.Batch/Action/Reply` 在首次定义后由后续任务按同名引用；`Update`、`UpdateSafety`、`ApplySafety`、`HandleBatch` 签名保持一致。
- **Review Focus:** PS2 失联（T5/T7）、避障 disarm（T6/T7）、UART 坏帧（T8）、循迹顺序（T5）、MPU 缺失（T6）均有对应测试；I2C 缺失由 OLED `FlushPage` 失败保留 dirty、MPU `Healthy` 与实车清单覆盖。
