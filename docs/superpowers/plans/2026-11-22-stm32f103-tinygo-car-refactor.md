# STM32F103C8T6 TinyGo 双车重构实施计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 在保持两台 STM32F103C8T6 小车可独立编译、独立烧录的前提下，重构 `app/stm32/akeman` 与 `app/stm32/arcade`，修复已知缺陷，优化控制与避障，重设计 UART/蓝牙协议，并补齐需求、实现、协议、硬件、验证文档及 Claude Code 系统提示词。

**Architecture:** 两个入口只保留引脚表、初始化、10ms 单循环、OLED 与硬件动作；纯控制数学与避障状态机集中到不依赖 `machine` 的 `pkg/car`；新协议编解码集中到 `pkg/protocol`，固件与上位机共用。两车继续各自编译，不引入运行时 Board 抽象或构建标签。

**Tech Stack:** TinyGo 0.44.0、Go 1.25.1、STM32F103C8T6（bluepill）、`tinygo.org/x/drivers`（PCA9685/SSD1306/MPU6050）、现有 `sensor/*` 与 `pkg/*` 驱动。

**Spec:** `docs/superpowers/specs/2026-11-22-stm32f103-tinygo-car-refactor-design.md`

## Global Constraints

- 模块路径：`github.com/zombie-k/tinygo`。
- 两车构建命令：
  - `tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman`
  - `tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade`
- akeman 重构前 Flash **62,804 / 65,536 字节（96%）**，重构后不得超过 **63,000 字节**；arcade 不得超过 **62,000 字节**。每个代码任务结束必须报告 `-size short` 结果。
- `pkg/car` 不得导入 `machine` 或任何硬件驱动包；只允许标准库；不得在控制路径分配堆内存。
- `pkg/protocol` 不得导入 `machine`；只依赖 `encoding/binary` 等基础库；不得分配堆内存。
- 两个 `app/stm32/*` 自行保留引脚表；不得新增 `Board` 结构体、`boards/` 子包或构建标签。
- 不修改 `test/`、`terminal/`、`stm32/`、`xiangqian5/`、`examples/`、`sensor/display` 等遗留实验目录。
- 所有新增/修改 Go 文件必须 `gofmt`；注释与文档使用中文，代码标识符使用英文。
- 控制参数未经实车验证，不得在文档或提交信息中声称“已调好”。
- 提交前必须执行：`gofmt -l pkg/car pkg/protocol app/stm32 host/link host/ioctrl`、`go test ./pkg/car ./pkg/protocol`、两车 `tinygo build -size short`。
- 串口/蓝牙协议默认波特率 115200，8N1；新帧最长 42 字节。
- 舵机参数：PCA9685 周期 20ms；通用脉宽 0.5–2.5ms；前轮转向 1.166–1.833ms。
- 默认避障转向：弧线转向；坦克式保留为配置项。
- 失联停车默认开启（`StopOnLinkLoss=true`），循迹/自动模式可在配置中关闭。

---

## 文件结构

### 新建

| 文件 | 职责 |
|---|---|
| `pkg/car/motion.go` | 限幅、差速/阿克曼混控、轮速换算、舵机脉宽/占空比换算、L298N 速度归一化 |
| `pkg/car/control.go` | 循迹 PID 转向、偏航转向、按角度结束判断 |
| `pkg/car/mode.go` | 手动/循迹/Link 模式纯输出函数与模式常量 |
| `pkg/car/avoid.go` | 避障选向 + 非阻塞扫描状态机 |
| `pkg/car/*_test.go` | 上述纯逻辑的单元测试 |
| `pkg/protocol/protocol.go` | 新协议常量、Packet、CRC-8、Parser、遥测编解码 |
| `pkg/protocol/protocol_test.go` | 金帧、往返、重同步、遥测测试 |
| `app/stm32/akeman/main.go` | akeman 入口：引脚、初始化、单循环、模式、避障执行、OLED、UART |
| `app/stm32/akeman/config.go` | akeman 可调参数与避障配置 |
| `app/stm32/arcade/main.go` | arcade 入口 |
| `app/stm32/arcade/config.go` | arcade 可调参数 |
| `host/gui/protocol.py` | 上位机 Python 协议实现 |
| `docs/analysis.md`、`docs/requirements.md`、`docs/implementation.md`、`docs/protocol.md`、`docs/hardware.md`、`docs/verification.md` | 交付文档 |
| `README.md`、`.gitignore`、`CLAUDE.md` | 项目入口与提示词 |
| `.claude/skills/stm32-tinygo-car/SKILL.md`、`references/*.md` | Claude Code 项目技能 |

### 修改

| 文件 | 改动 |
|---|---|
| `pkg/tool/tool.go` | `Itoa` 支持负数；新增 `BoolStr` |
| `sensor/motor/l298n.go` | 删除 `0xFFFF` 哨兵；使用 `car.NormalizeMotorSpeed` |
| `sensor/tracking/track.go` | 新增 `GetMask() uint16`，供遥测使用 |
| `host/ioctrl/cmd.go` | 改用 `pkg/protocol`，重写 CLI |
| `host/pi4b/main.go` | 改用 `pkg/protocol` |
| `host/gamepad/joycon.go` | 改用 `pkg/protocol` |
| `host/gui/ui.py`、`host/gui/pid.py`、`host/gui/simulator.py` | 改用 `protocol.py` |
| `docs/superpowers/specs/2026-11-22-...-design.md` | 若实现中发现与协议/接口不一致，同步修订 |

### 删除

| 文件 | 原因 |
|---|---|
| `pkg/dwt/dwt.go` | 整文件被注释，保留 `dwt_fix_coldstart.go` 即可 |
| `app/stm32/akeman/car.go.bak`、`car.go.bak2` | 旧备份，git 历史可追溯 |
| `app/stm32/akeman/car.go`、`app/stm32/arcade/car.go` | 由 `main.go` 替代 |

---

## Task 1: 基线、构建说明与仓库卫生

**Files:**
- Create: `.gitignore`
- Create: `README.md`
- Create: `docs/verification.md`

**Interfaces:**
- Consumes: 无
- Produces: 后续任务使用的构建命令、基线尺寸、验证记录模板。

- [ ] **Step 1: 写入 `.gitignore`**

```gitignore
# IDE
.idea/
*.swp
*.swo

# TinyGo / 构建产物
*.elf
*.hex
*.bin
*.map
build/
dist/

# 临时文件
*.tmp
*.log
```

- [ ] **Step 2: 写入 `README.md`**

内容必须包含：

```markdown
# TinyGo STM32F103C8T6 双车项目

两台基于 STM32F103C8T6（Blue Pill）的 TinyGo 小车：

| 目录 | 车型 | 说明 |
|---|---|---|
| `app/stm32/akeman` | 阿克曼 | 前轮转向舵机 + 后轮差速，MPU6050，自动避障 |
| `app/stm32/arcade` | 差速 | 左右轮差速，PS2 手动 + 循迹 |

## 构建

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
```

## 烧录

```bash
tinygo flash -target=bluepill ./app/stm32/akeman
tinygo flash -target=bluepill ./app/stm32/arcade
```

## 测试

```bash
go test ./pkg/car ./pkg/protocol
```

## 文档

- 需求：`docs/requirements.md`
- 实现说明：`docs/implementation.md`
- 协议：`docs/protocol.md`
- 硬件与接线：`docs/hardware.md`
- 验证清单：`docs/verification.md`
- 重构分析：`docs/analysis.md`
```

- [ ] **Step 3: 写入 `docs/verification.md` 基线**

```markdown
# 验证记录

## 基线（2026-11-22，重构前）

| 固件 | code | data | bss | Flash | RAM |
|---|---:|---:|---:|---:|---:|
| akeman | 56,580 | 6,224 | 2,632 | 62,804 / 65,536 | 8,856 / 20,480 |
| arcade | 51,796 | 6,204 | 2,584 | 58,000 / 65,536 | 8,788 / 20,480 |

构建命令：

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
```

## 单元测试

（待填）

## 实车清单

（待填，模板见 Task 17）
```

- [ ] **Step 4: 验证文件已创建**

Run: `ls -l .gitignore README.md docs/verification.md`
Expected: 三个文件存在。

- [ ] **Step 5: 提交**

```bash
git add .gitignore README.md docs/verification.md
git commit -m "docs: add project readme, gitignore and baseline verification"
```

---

## Task 2: `pkg/car` 运动学纯函数

**Files:**
- Create: `pkg/car/motion.go`
- Test: `pkg/car/motion_test.go`

**Interfaces:**
- Consumes: 无。
- Produces:
  - `type ServoConfig struct { MinPulseNs, MaxPulseNs, PeriodUs int; TickResolution uint32 }`
  - `func Clamp100(v int32) int16`
  - `func NormalizeMotorSpeed(speed int16) (dir int8, magnitude int16)`
  - `func ArcadeMix(throttle, turn int16) (left, right int16)`
  - `func AckermannMix(throttle, turn int16) (left, right int16)`
  - `func WheelToArcade(left, right int16) (throttle, turn int16)`
  - `func ServoTurnPulse(turn int16, cfg ServoConfig) int`
  - `func ServoAnglePulse(angle int, cfg ServoConfig) int`
  - `func PulseToTick(pulseNs int, cfg ServoConfig) uint32`

- [ ] **Step 1: 写失败测试**

```go
package car

import "testing"

func TestClamp100(t *testing.T) {
	cases := []struct {
		in   int32
		want int16
	}{
		{-101, -100}, {-100, -100}, {-1, -1}, {0, 0}, {1, 1}, {100, 100}, {101, 100},
	}
	for _, tc := range cases {
		if got := Clamp100(tc.in); got != tc.want {
			t.Fatalf("Clamp100(%d) = %d, want %d", tc.in, got, tc.want)
		}
	}
}

func TestArcadeMix(t *testing.T) {
	cases := []struct {
		throttle, turn, left, right int16
	}{
		{0, 0, 0, 0},
		{100, 0, 100, 100},
		{100, 50, 100, 50},
		{-100, -50, -100, -50},
		{100, 100, 100, 0},
		{100, -100, 0, 100},
	}
	for _, tc := range cases {
		l, r := ArcadeMix(tc.throttle, tc.turn)
		if l != tc.left || r != tc.right {
			t.Fatalf("ArcadeMix(%d,%d) = (%d,%d), want (%d,%d)",
				tc.throttle, tc.turn, l, r, tc.left, tc.right)
		}
	}
}

func TestAckermannMix(t *testing.T) {
	cases := []struct {
		throttle, turn, left, right int16
	}{
		{0, 0, 0, 0},
		{100, 0, 100, 100},
		{100, 50, 100, 50},
		{100, -50, 50, 100},
		{-100, 50, -100, -50},
		{100, 100, 100, 0},
		{-100, -100, 0, -100},
	}
	for _, tc := range cases {
		l, r := AckermannMix(tc.throttle, tc.turn)
		if l != tc.left || r != tc.right {
			t.Fatalf("AckermannMix(%d,%d) = (%d,%d), want (%d,%d)",
				tc.throttle, tc.turn, l, r, tc.left, tc.right)
		}
	}
}

func TestWheelToArcade(t *testing.T) {
	cases := []struct {
		left, right, throttle, turn int16
	}{
		{100, 100, 100, 0},
		{100, 0, 50, 50},
		{0, 100, 50, -50},
		{-100, 100, 0, -100},
	}
	for _, tc := range cases {
		th, tu := WheelToArcade(tc.left, tc.right)
		if th != tc.throttle || tu != tc.turn {
			t.Fatalf("WheelToArcade(%d,%d) = (%d,%d), want (%d,%d)",
				tc.left, tc.right, th, tu, tc.throttle, tc.turn)
		}
	}
}

func TestNormalizeMotorSpeed(t *testing.T) {
	cases := []struct {
		in   int16
		dir  int8
		mag  int16
	}{
		{-101, -1, 100},
		{-1, -1, 1},
		{0, 0, 0},
		{1, 1, 1},
		{100, 1, 100},
		{101, 1, 100},
	}
	for _, tc := range cases {
		d, m := NormalizeMotorSpeed(tc.in)
		if d != tc.dir || m != tc.mag {
			t.Fatalf("NormalizeMotorSpeed(%d) = (%d,%d), want (%d,%d)",
				tc.in, d, m, tc.dir, tc.mag)
		}
	}
}

func TestServoPulse(t *testing.T) {
	cfg := ServoConfig{
		MinPulseNs: 1_166_666,
		MaxPulseNs: 1_833_333,
		PeriodUs:   20_000,
		TickResolution: 4096,
	}
	if got := ServoTurnPulse(-100, cfg); got != cfg.MinPulseNs {
		t.Fatalf("turn -100 = %d, want %d", got, cfg.MinPulseNs)
	}
	if got := ServoTurnPulse(100, cfg); got != cfg.MaxPulseNs {
		t.Fatalf("turn 100 = %d, want %d", got, cfg.MaxPulseNs)
	}
	if got := ServoAnglePulse(0, cfg); got != cfg.MinPulseNs {
		t.Fatalf("angle 0 = %d, want %d", got, cfg.MinPulseNs)
	}
	if got := ServoAnglePulse(180, cfg); got != cfg.MaxPulseNs {
		t.Fatalf("angle 180 = %d, want %d", got, cfg.MaxPulseNs)
	}
	if got := ServoAnglePulse(-5, cfg); got != cfg.MinPulseNs {
		t.Fatalf("angle -5 = %d, want %d", got, cfg.MinPulseNs)
	}
	if got := ServoAnglePulse(185, cfg); got != cfg.MaxPulseNs {
		t.Fatalf("angle 185 = %d, want %d", got, cfg.MaxPulseNs)
	}
}

func TestPulseToTick(t *testing.T) {
	cfg := ServoConfig{
		MinPulseNs: 500_000,
		MaxPulseNs: 2_500_000,
		PeriodUs:   20_000,
		TickResolution: 4096,
	}
	cases := []struct {
		pulse int
		tick  uint32
	}{
		{500_000, 102},
		{1_500_000, 307},
		{2_500_000, 512},
		{2_600_000, 512},
	}
	for _, tc := range cases {
		if got := PulseToTick(tc.pulse, cfg); got != tc.tick {
			t.Fatalf("PulseToTick(%d) = %d, want %d", tc.pulse, got, tc.tick)
		}
	}
}
```

- [ ] **Step 2: 运行测试确认失败**

Run: `go test ./pkg/car -run 'TestClamp100|TestArcadeMix|TestAckermannMix|TestWheelToArcade|TestNormalizeMotorSpeed|TestServoPulse|TestPulseToTick' -v`
Expected: FAIL，提示 `pkg/car` 不存在或符号未定义。

- [ ] **Step 3: 实现 `pkg/car/motion.go`**

```go
package car

// ServoConfig 描述一路舵机的脉宽范围与 PCA9685 周期。
type ServoConfig struct {
	MinPulseNs    int
	MaxPulseNs    int
	PeriodUs      int
	TickResolution uint32
}

// Clamp100 将任意整数限制在 -100..100。
func Clamp100(v int32) int16 {
	if v > 100 {
		return 100
	}
	if v < -100 {
		return -100
	}
	return int16(v)
}

// NormalizeMotorSpeed 把 -100..100 的速度拆成方向与绝对值。
// 方向：1 前进，-1 后退，0 停止。超出范围先夹紧。
func NormalizeMotorSpeed(speed int16) (dir int8, magnitude int16) {
	if speed > 100 {
		speed = 100
	}
	if speed < -100 {
		speed = -100
	}
	switch {
	case speed > 0:
		return 1, speed
	case speed < 0:
		return -1, -speed
	default:
		return 0, 0
	}
}

// ArcadeMix 差速混控：左 = 油门 + 转向，右 = 油门 - 转向。
func ArcadeMix(throttle, turn int16) (left, right int16) {
	return Clamp100(int32(throttle) + int32(turn)),
		Clamp100(int32(throttle) - int32(turn))
}

// AckermannMix 阿克曼混控：转向内侧轮降速，外侧轮保持。
func AckermannMix(throttle, turn int16) (left, right int16) {
	t := Clamp100(int32(throttle))
	s := Clamp100(int32(turn))
	switch {
	case s > 0:
		return t, int16(int32(t) * int32(100-s) / 100)
	case s < 0:
		return int16(int32(t) * int32(100+s) / 100), t
	default:
		return t, t
	}
}

// WheelToArcade 把左右轮速度反解为油门/转向，便于 Link 模式使用。
func WheelToArcade(left, right int16) (throttle, turn int16) {
	l := int32(Clamp100(int32(left)))
	r := int32(Clamp100(int32(right)))
	return Clamp100((l + r) / 2), Clamp100((l - r) / 2)
}

// ServoTurnPulse 把 -100..100 的转向量映射到前轮舵机脉宽。
func ServoTurnPulse(turn int16, cfg ServoConfig) int {
	t := int64(Clamp100(int32(turn)))
	return int(int64(cfg.MinPulseNs) +
		int64(cfg.MaxPulseNs-cfg.MinPulseNs)*(t+100)/200)
}

// ServoAnglePulse 把 0..180 的角度映射到舵机脉宽。
func ServoAnglePulse(angle int, cfg ServoConfig) int {
	if angle < 0 {
		angle = 0
	}
	if angle > 180 {
		angle = 180
	}
	return int(int64(cfg.MinPulseNs) +
		int64(cfg.MaxPulseNs-cfg.MinPulseNs)*int64(angle)/180)
}

// PulseToTick 把纳秒脉宽换算为 PCA9685 的比较值。
func PulseToTick(pulseNs int, cfg ServoConfig) uint32 {
	if cfg.TickResolution == 0 || cfg.PeriodUs <= 0 {
		return 0
	}
	if pulseNs < cfg.MinPulseNs {
		pulseNs = cfg.MinPulseNs
	}
	if pulseNs > cfg.MaxPulseNs {
		pulseNs = cfg.MaxPulseNs
	}
	tick := uint32(pulseNs/1000) * cfg.TickResolution / uint32(cfg.PeriodUs)
	if tick >= cfg.TickResolution {
		tick = cfg.TickResolution - 1
	}
	return tick
}
```

- [ ] **Step 4: 运行测试确认通过**

Run: `gofmt -w pkg/car/motion.go pkg/car/motion_test.go && go test ./pkg/car -v`
Expected: PASS（Task 4/5/6 新增测试前，本包只有本任务测试）。

- [ ] **Step 5: 提交**

```bash
git add pkg/car/motion.go pkg/car/motion_test.go
git commit -m "feat(car): add pure motion and servo conversion helpers"
```

---

## Task 3: `pkg/tool` 负数 Itoa 与 BoolStr

**Files:**
- Modify: `pkg/tool/tool.go`
- Test: `pkg/tool/tool_test.go`

**Interfaces:**
- Consumes: 无。
- Produces:
  - `func Itoa(val int) string`（支持负数和 0）
  - `func BoolStr(v bool) string`（`"true"` / `"false"`）

- [ ] **Step 1: 写失败测试**

```go
package tool

import "testing"

func TestItoa(t *testing.T) {
	cases := []struct {
		in   int
		want string
	}{
		{0, "0"},
		{1, "1"},
		{-1, "-1"},
		{10, "10"},
		{-10, "-10"},
		{123, "123"},
		{-123, "-123"},
	}
	for _, tc := range cases {
		if got := Itoa(tc.in); got != tc.want {
			t.Fatalf("Itoa(%d) = %q, want %q", tc.in, got, tc.want)
		}
	}
}

func TestBoolStr(t *testing.T) {
	if got := BoolStr(true); got != "true" {
		t.Fatalf("BoolStr(true) = %q", got)
	}
	if got := BoolStr(false); got != "false" {
		t.Fatalf("BoolStr(false) = %q", got)
	}
}
```

- [ ] **Step 2: 运行测试确认失败**

Run: `go test ./pkg/tool -v`
Expected: FAIL，`Itoa(-1)` 返回空串，`BoolStr` 未定义。

- [ ] **Step 3: 修改 `pkg/tool/tool.go`**

```go
package tool

// Itoa 整数转字符串，支持负数。
func Itoa(val int) string {
	if val == 0 {
		return "0"
	}
	neg := val < 0
	var u uint
	if neg {
		u = uint(-val)
	} else {
		u = uint(val)
	}
	var buf [20]byte
	i := len(buf)
	for u > 0 {
		i--
		buf[i] = byte('0' + u%10)
		u /= 10
	}
	if neg {
		i--
		buf[i] = '-'
	}
	return string(buf[i:])
}

// BoolStr 返回小写布尔字符串，替代 strconv.FormatBool 以节省 Flash。
func BoolStr(v bool) string {
	if v {
		return "true"
	}
	return "false"
}

var digits = "0123456789ABCDEF"

func HexString(code uint32) string {
	str := "0x"
	for i := 7; i >= 0; i-- {
		shift := i * 4
		val := (code >> shift) & 0xF
		str += string('0' + digits[val])
	}
	return str
}

func Clamp16(x int16) int16 {
	if x > 100 {
		return 100
	}
	if x < -100 {
		return -100
	}
	return x
}
```

- [ ] **Step 4: 运行测试确认通过**

Run: `gofmt -w pkg/tool/tool.go pkg/tool/tool_test.go && go test ./pkg/tool -v`
Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add pkg/tool/tool.go pkg/tool/tool_test.go
git commit -m "fix(tool): support negative ints in Itoa and add BoolStr"
```

---

## Task 4: `pkg/car` 控制辅助

**Files:**
- Create: `pkg/car/control.go`
- Test: `pkg/car/control_test.go`

**Interfaces:**
- Consumes: `github.com/zombie-k/tinygo/pkg/pid`、`Clamp100`。
- Produces:
  - `type PIDConfig struct { Kp, Ki, Kd int32; MaxIntegral int32 }`
  - `type TrackerConfig struct { MaxTurnMin, MaxTurnMax, TurnPerLevel int16; PID PIDConfig }`
  - `func TrackerTurn(err int32, level int16, ctrl *pid.Controller, cfg TrackerConfig) int16`
  - `func YawTurn(errorCentiDeg, gainP int32) int16`
  - `func YawReached(deltaCentiDeg, targetCentiDeg, toleranceCentiDeg int32, left bool) bool`

- [ ] **Step 1: 写失败测试**

```go
package car

import (
	"testing"

	"github.com/zombie-k/tinygo/pkg/pid"
)

func TestTrackerTurn(t *testing.T) {
	// 用 Kd=0 隔离方向与限幅；默认 Kd=800 会在较大误差时饱和。
	ctrl := pid.New(300, 0, 0)
	cfg := TrackerConfig{MaxTurnMin: 30, MaxTurnMax: 100, TurnPerLevel: 2}

	if got := TrackerTurn(100, 50, ctrl, cfg); got != -30 {
		t.Fatalf("err=100 level=50: got %d, want -30", got)
	}
	ctrl.Reset()
	if got := TrackerTurn(-100, 50, ctrl, cfg); got != 30 {
		t.Fatalf("err=-100 level=50: got %d, want 30", got)
	}
	ctrl.Reset()
	if got := TrackerTurn(200, 10, ctrl, cfg); got != -30 {
		t.Fatalf("err=200 level=10: got %d, want -30", got)
	}
	ctrl.Reset()
	if got := TrackerTurn(200, 0, ctrl, cfg); got != -30 {
		t.Fatalf("err=200 level=0: got %d, want -30", got)
	}
}

func TestYawTurn(t *testing.T) {
	cases := []struct {
		err, gain int32
		want      int16
	}{
		{9000, 2, 100},
		{-9000, 2, -100},
		{9000, 0, 0},
		{500, 2, 10},
	}
	for _, tc := range cases {
		if got := YawTurn(tc.err, tc.gain); got != tc.want {
			t.Fatalf("YawTurn(%d,%d) = %d, want %d", tc.err, tc.gain, got, tc.want)
		}
	}
}

func TestYawReached(t *testing.T) {
	cases := []struct {
		delta, target, tol int32
		left               bool
		want               bool
	}{
		{-8500, 9000, 500, true, true},
		{-8499, 9000, 500, true, false},
		{8500, 9000, 500, false, true},
		{8499, 9000, 500, false, false},
		{18000, 18000, 500, false, true},
	}
	for _, tc := range cases {
		if got := YawReached(tc.delta, tc.target, tc.tol, tc.left); got != tc.want {
			t.Fatalf("YawReached(%d,%d,%d,%v) = %v, want %v",
				tc.delta, tc.target, tc.tol, tc.left, got, tc.want)
		}
	}
}
```

- [ ] **Step 2: 运行测试确认失败**

Run: `go test ./pkg/car -run 'TestTrackerTurn|TestYawTurn|TestYawReached' -v`
Expected: FAIL，符号未定义。

- [ ] **Step 3: 实现 `pkg/car/control.go`**

```go
package car

import "github.com/zombie-k/tinygo/pkg/pid"

// PIDConfig 是循迹 PID 的默认参数。
type PIDConfig struct {
	Kp, Ki, Kd  int32
	MaxIntegral int32
}

// TrackerConfig 描述循迹转向的限幅策略。
type TrackerConfig struct {
	MaxTurnMin  int16
	MaxTurnMax  int16
	TurnPerLevel int16
	PID         PIDConfig
}

// TrackerTurn 计算循迹转向量。err 为五路循迹误差（约 -200..200）。
func TrackerTurn(err int32, level int16, ctrl *pid.Controller, cfg TrackerConfig) int16 {
	if level < 0 {
		level = 0
	}
	if level > 100 {
		level = 100
	}
	turn := Clamp100(ctrl.Compute(0, err) / 1000)

	maxTurn := int16(int32(level) * int32(cfg.TurnPerLevel))
	if maxTurn < cfg.MaxTurnMin {
		maxTurn = cfg.MaxTurnMin
	}
	if maxTurn > cfg.MaxTurnMax {
		maxTurn = cfg.MaxTurnMax
	}
	if turn > maxTurn {
		turn = maxTurn
	}
	if turn < -maxTurn {
		turn = -maxTurn
	}
	return turn
}

// YawTurn 根据偏航误差计算转向量，gainP 一般取 2..5。
func YawTurn(errorCentiDeg, gainP int32) int16 {
	return Clamp100(errorCentiDeg * gainP / 100)
}

// YawReached 判断偏航增量是否达到目标角度。
// 约定右转为正；left=true 时检查负方向。
func YawReached(deltaCentiDeg, targetCentiDeg, toleranceCentiDeg int32, left bool) bool {
	if toleranceCentiDeg < 0 {
		toleranceCentiDeg = 0
	}
	threshold := targetCentiDeg - toleranceCentiDeg
	if threshold < 0 {
		threshold = 0
	}
	if left {
		return deltaCentiDeg <= -threshold
	}
	return deltaCentiDeg >= threshold
}
```

- [ ] **Step 4: 运行测试确认通过**

Run: `gofmt -w pkg/car/control.go pkg/car/control_test.go && go test ./pkg/car -v`
Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add pkg/car/control.go pkg/car/control_test.go
git commit -m "feat(car): add tracker and yaw control helpers"
```

---

## Task 5: `pkg/car` 模式输出

**Files:**
- Create: `pkg/car/mode.go`
- Test: `pkg/car/mode_test.go`

**Interfaces:**
- Consumes: `Clamp100`、`TrackerTurn`、`TrackerConfig`、`pid.Controller`。
- Produces:
  - `type Mode uint8`，常量 `ModeManual=0`、`ModeTracker=1`、`ModeAuto=2`、`ModeLink=3`
  - `type ManualConfig struct { Level, SteeringGainPct, ObstacleThrottleCap int16 }`
  - `func ManualOutput(stickY, stickX int16, obstacle bool, cfg ManualConfig) (throttle, turn int16)`
  - `func TrackerOutput(err int32, level int16, ctrl *pid.Controller, cfg TrackerConfig) (throttle, turn int16)`
  - `func LinkOutput(throttle, turn int16) (int16, int16)`

- [ ] **Step 1: 写失败测试**

```go
package car

import (
	"testing"

	"github.com/zombie-k/tinygo/pkg/pid"
)

func TestManualOutput(t *testing.T) {
	cfg := ManualConfig{Level: 50, SteeringGainPct: 100, ObstacleThrottleCap: 30}
	th, tu := ManualOutput(90, 90, false, cfg)
	if th != 45 || tu != 90 {
		t.Fatalf("no obstacle: got (%d,%d), want (45,90)", th, tu)
	}
	th, _ = ManualOutput(90, 0, true, cfg)
	if th != 30 {
		t.Fatalf("obstacle cap: got %d, want 30", th)
	}
	th, _ = ManualOutput(-90, 0, true, cfg)
	if th != -45 {
		t.Fatalf("reverse not capped: got %d, want -45", th)
	}
	th, tu = ManualOutput(0, 0, false, cfg)
	if th != 0 || tu != 0 {
		t.Fatalf("center: got (%d,%d)", th, tu)
	}
}

func TestTrackerOutput(t *testing.T) {
	ctrl := pid.New(300, 0, 0)
	cfg := TrackerConfig{MaxTurnMin: 30, MaxTurnMax: 100, TurnPerLevel: 2}
	th, tu := TrackerOutput(100, 50, ctrl, cfg)
	if th != 50 || tu != -30 {
		t.Fatalf("got (%d,%d), want (50,-30)", th, tu)
	}
}

func TestLinkOutput(t *testing.T) {
	th, tu := LinkOutput(120, -130)
	if th != 100 || tu != -100 {
		t.Fatalf("got (%d,%d), want (100,-100)", th, tu)
	}
}
```

- [ ] **Step 2: 运行测试确认失败**

Run: `go test ./pkg/car -run 'TestManualOutput|TestTrackerOutput|TestLinkOutput' -v`
Expected: FAIL。

- [ ] **Step 3: 实现 `pkg/car/mode.go`**

```go
package car

import "github.com/zombie-k/tinygo/pkg/pid"

// Mode 是固件运行模式。
type Mode uint8

const (
	ModeManual  Mode = 0
	ModeTracker Mode = 1
	ModeAuto    Mode = 2
	ModeLink    Mode = 3
)

// ManualConfig 是手动模式的缩放参数。
type ManualConfig struct {
	Level               int16
	SteeringGainPct     int16
	ObstacleThrottleCap int16
}

// ManualOutput 计算手动模式的油门与转向。level 只在这里缩放一次。
func ManualOutput(stickY, stickX int16, obstacle bool, cfg ManualConfig) (throttle, turn int16) {
	level := cfg.Level
	if level < 0 {
		level = 0
	}
	if level > 100 {
		level = 100
	}
	throttle = Clamp100(int32(stickY) * int32(level) / 100)
	turn = Clamp100(int32(stickX) * int32(cfg.SteeringGainPct) / 100)
	if obstacle && cfg.ObstacleThrottleCap > 0 && throttle > cfg.ObstacleThrottleCap {
		throttle = cfg.ObstacleThrottleCap
	}
	return throttle, turn
}

// TrackerOutput 返回循迹模式的油门与转向。
func TrackerOutput(err int32, level int16, ctrl *pid.Controller, cfg TrackerConfig) (throttle, turn int16) {
	return Clamp100(int32(level)), TrackerTurn(err, level, ctrl, cfg)
}

// LinkOutput 对 Link 模式下发值做限幅。
func LinkOutput(throttle, turn int16) (int16, int16) {
	return Clamp100(int32(throttle)), Clamp100(int32(turn))
}
```

- [ ] **Step 4: 运行测试确认通过**

Run: `gofmt -w pkg/car/mode.go pkg/car/mode_test.go && go test ./pkg/car -v`
Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add pkg/car/mode.go pkg/car/mode_test.go
git commit -m "feat(car): add manual, tracker and link mode outputs"
```

---

## Task 6: `pkg/car` 避障决策与状态机

**Files:**
- Create: `pkg/car/avoid.go`
- Test: `pkg/car/avoid_test.go`

**Interfaces:**
- Consumes: `Clamp100`、`YawReached`。
- Produces:
  - `type TurnMode uint8`，常量 `TurnArc=0`、`TurnTank=1`
  - `type AvoidConfig`、`AvoidState`、`AvoidInput`、`AvoidOutput`、`AvoidChoice`
  - `func ChooseDirection(dists [4]int32, irLeft, irRight bool, cfg AvoidConfig) AvoidChoice`
  - `func NewAvoider(cfg AvoidConfig) *Avoider`
  - `func (a *Avoider) Reset()`
  - `func (a *Avoider) State() AvoidState`
  - `func (a *Avoider) Update(in AvoidInput) AvoidOutput`

- [ ] **Step 1: 写失败测试**

```go
package car

import "testing"

func testAvoidConfig() AvoidConfig {
	return AvoidConfig{
		ThresholdMM:          350,
		ScanAngles:           [4]int{180, 135, 45, 0},
		SettleMs:             300,
		MeasureTimeoutMs:     150,
		Prefer45HysteresisMM: 100,
		ArcThrottle:          60,
		TankSpeed:            50,
		Turn45Ms:             2500,
		Turn90Ms:             3000,
		Turn180Ms:            4000,
		YawToleranceCenti:    500,
		CooldownMs:           300,
		SettleAfterTurnMs:    300,
		UseYaw:               true,
		TurnMode:             TurnArc,
	}
}

func TestChooseDirection(t *testing.T) {
	cfg := testAvoidConfig()
	cases := []struct {
		name       string
		dists      [4]int32
		irL, irR   bool
		wantLeft   bool
		wantTarget int32
	}{
		{"left45_preferred", [4]int32{1000, 900, 200, 200}, false, false, true, 4500},
		{"left90_when_45_far", [4]int32{1000, 800, 200, 200}, false, false, true, 9000},
		{"right45_preferred", [4]int32{100, 100, 800, 900}, false, false, false, 4500},
		{"right90_when_45_far", [4]int32{100, 100, 200, 1000}, false, false, false, 9000},
		{"all_blocked", [4]int32{0, 0, 0, 0}, false, false, true, 18000},
		{"ir_left_blocks_left", [4]int32{1000, 1000, 500, 500}, true, false, false, 4500},
		{"both_ir_blocked", [4]int32{1000, 1000, 1000, 1000}, true, true, true, 18000},
	}
	for _, tc := range cases {
		got := ChooseDirection(tc.dists, tc.irL, tc.irR, cfg)
		if got.TurnLeft != tc.wantLeft || got.TargetCentiDeg != tc.wantTarget {
			t.Fatalf("%s: got left=%v target=%d, want left=%v target=%d",
				tc.name, got.TurnLeft, got.TargetCentiDeg, tc.wantLeft, tc.wantTarget)
		}
	}
}

func TestAvoidIdleAndTrigger(t *testing.T) {
	a := NewAvoider(testAvoidConfig())
	out := a.Update(AvoidInput{NowMs: 0, DistanceMM: 500, BaseThrottle: 50})
	if out.State != AvoidIdle || out.Throttle != 50 || out.SonarAngle != 90 {
		t.Fatalf("idle: %+v", out)
	}
	out = a.Update(AvoidInput{NowMs: 20, DistanceMM: 300, BaseThrottle: 50})
	if out.State != AvoidStop || out.Throttle != 0 || out.Turn != 0 {
		t.Fatalf("trigger: %+v", out)
	}
}

func driveUntilTurn(t *testing.T, a *Avoider, feedDist bool) (AvoidOutput, int64, uint32) {
	t.Helper()
	now := int64(0)
	seq := uint32(0)
	a.Update(AvoidInput{NowMs: 0, IRLeft: true})
	for i := 0; i < 600; i++ {
		now += 20
		var d int32 = -1
		if now%50 == 0 {
			seq++
			if feedDist {
				d = 1000
			}
		}
		out := a.Update(AvoidInput{
			NowMs: now, DistanceMM: d, SampleSeq: seq,
			IRLeft: true, YawCentiDeg: 0,
		})
		if out.State == AvoidTurn {
			return out, now, seq
		}
	}
	t.Fatal("avoid state machine did not reach Turn")
	return AvoidOutput{}, 0, 0
}

func TestAvoidScanAndArcTurn(t *testing.T) {
	cfg := testAvoidConfig()
	a := NewAvoider(cfg)
	out, now, seq := driveUntilTurn(t, a, true)
	if out.TurnLeft {
		t.Fatalf("IR left should choose right turn: %+v", out)
	}
	if out.Throttle != cfg.ArcThrottle || out.Turn != 100 {
		t.Fatalf("arc turn output: throttle=%d turn=%d", out.Throttle, out.Turn)
	}

	now += 20
	out = a.Update(AvoidInput{NowMs: now, SampleSeq: seq, YawCentiDeg: 4000})
	if out.State != AvoidSettleAfterTurn {
		t.Fatalf("yaw reached: want SettleAfterTurn, got %v", out.State)
	}
	now += cfg.SettleAfterTurnMs
	out = a.Update(AvoidInput{NowMs: now, SampleSeq: seq})
	if out.State != AvoidCooldown {
		t.Fatalf("want Cooldown, got %v", out.State)
	}
	now += cfg.CooldownMs
	out = a.Update(AvoidInput{NowMs: now, SampleSeq: seq, BaseThrottle: 50})
	if out.State != AvoidIdle || !out.Done || out.Throttle != 50 {
		t.Fatalf("cooldown done: %+v", out)
	}
}

func TestAvoidMeasureTimeout(t *testing.T) {
	a := NewAvoider(testAvoidConfig())
	out, _, _ := driveUntilTurn(t, a, false)
	if out.State != AvoidTurn {
		t.Fatalf("timeout path did not reach Turn: %+v", out)
	}
}

func TestAvoidTankMode(t *testing.T) {
	cfg := testAvoidConfig()
	cfg.TurnMode = TurnTank
	a := NewAvoider(cfg)
	out, _, _ := driveUntilTurn(t, a, true)
	if out.State != AvoidTurn || out.TurnLeft {
		t.Fatalf("tank decide: %+v", out)
	}
	if out.Throttle != 0 || out.Turn != 0 {
		t.Fatalf("tank mode should leave drive to app: %+v", out)
	}
}

func TestAvoidReset(t *testing.T) {
	a := NewAvoider(testAvoidConfig())
	a.Update(AvoidInput{NowMs: 0, IRLeft: true})
	a.Reset()
	if a.State() != AvoidIdle {
		t.Fatalf("after reset: %v", a.State())
	}
}
```

- [ ] **Step 2: 运行测试确认失败**

Run: `go test ./pkg/car -run 'TestChooseDirection|TestAvoid' -v`
Expected: FAIL，符号未定义。

- [ ] **Step 3: 实现 `pkg/car/avoid.go`**

```go
package car

// AvoidScanCount 是避障扫描方向数。
const AvoidScanCount = 4

// TurnMode 选择避障转向方式。
type TurnMode uint8

const (
	TurnArc  TurnMode = 0 // 前轮打角 + 差速前行的弧线转向
	TurnTank TurnMode = 1 // 前轮打角 + 左右轮反向的原地转向
)

// AvoidConfig 是避障状态机的全部可调参数。
type AvoidConfig struct {
	ThresholdMM          int32
	ScanAngles           [AvoidScanCount]int
	SettleMs             int64
	MeasureTimeoutMs     int64
	Prefer45HysteresisMM int32
	ArcThrottle          int16
	TankSpeed            int16
	Turn45Ms             int64
	Turn90Ms             int64
	Turn180Ms            int64
	YawToleranceCenti    int32
	CooldownMs           int64
	SettleAfterTurnMs    int64
	UseYaw               bool
	TurnMode             TurnMode
}

// AvoidState 是避障状态机的状态。
type AvoidState uint8

const (
	AvoidIdle AvoidState = iota
	AvoidStop
	AvoidScanServo
	AvoidSettle
	AvoidMeasure
	AvoidDecide
	AvoidTurn
	AvoidSettleAfterTurn
	AvoidCooldown
)

// AvoidInput 是每个控制周期的输入。DistanceMM 为最近一次有效距离，
// SampleSeq 在每次新样本时递增，用于判断测量是否已更新。
type AvoidInput struct {
	NowMs        int64
	DistanceMM   int32
	SampleSeq    uint32
	IRLeft       bool
	IRRight      bool
	YawCentiDeg  int32
	HasIMU       bool
	BaseThrottle int16
}

// AvoidOutput 是状态机输出。Tank 模式下 Throttle/Turn 为 0，
// 由 app 根据 TurnLeft 自行执行原地转向。
type AvoidOutput struct {
	Throttle  int16
	Turn      int16
	SonarAngle int
	TurnLeft  bool
	State     AvoidState
	Done      bool
}

// AvoidChoice 是选向结果。
type AvoidChoice struct {
	TurnLeft       bool
	TargetCentiDeg int32
	TargetDeg      int
}

// ChooseDirection 融合红外并选择转向方向。dists 顺序为左90/左45/右45/右90。
func ChooseDirection(dists [AvoidScanCount]int32, irLeft, irRight bool, cfg AvoidConfig) AvoidChoice {
	d := dists
	if irLeft {
		d[0] = 0
		d[1] = 0
	}
	if irRight {
		d[2] = 0
		d[3] = 0
	}

	best := 0
	for i := 1; i < AvoidScanCount; i++ {
		if d[i] > d[best] {
			best = i
		}
	}
	if d[best] < cfg.ThresholdMM {
		return AvoidChoice{TurnLeft: true, TargetCentiDeg: 18000, TargetDeg: 180}
	}

	// 45° 与最优 90° 差距不大时，优先 45°，避免过度转向。
	if best == 0 && d[1] >= d[0]-cfg.Prefer45HysteresisMM {
		best = 1
	}
	if best == 3 && d[2] >= d[3]-cfg.Prefer45HysteresisMM {
		best = 2
	}

	switch best {
	case 0:
		return AvoidChoice{TurnLeft: true, TargetCentiDeg: 9000, TargetDeg: 90}
	case 1:
		return AvoidChoice{TurnLeft: true, TargetCentiDeg: 4500, TargetDeg: 45}
	case 2:
		return AvoidChoice{TurnLeft: false, TargetCentiDeg: 4500, TargetDeg: 45}
	default:
		return AvoidChoice{TurnLeft: false, TargetCentiDeg: 9000, TargetDeg: 90}
	}
}

// Avoider 是非阻塞避障状态机。
type Avoider struct {
	cfg AvoidConfig

	state           AvoidState
	phaseMs         int64
	angle           int
	dists           [AvoidScanCount]int32
	scanSeq         uint32
	turnLeft        bool
	turnTargetCenti int32
	startYawCenti   int32
}

func NewAvoider(cfg AvoidConfig) *Avoider {
	a := &Avoider{cfg: cfg}
	a.Reset()
	return a
}

func (a *Avoider) Reset() {
	a.state = AvoidIdle
	a.phaseMs = 0
	a.angle = 0
	a.dists = [AvoidScanCount]int32{-1, -1, -1, -1}
	a.scanSeq = 0
	a.turnLeft = false
	a.turnTargetCenti = 0
	a.startYawCenti = 0
}

func (a *Avoider) State() AvoidState {
	return a.state
}

func (a *Avoider) currentScanAngle() int {
	if a.angle < 0 || a.angle >= AvoidScanCount {
		return 90
	}
	return a.cfg.ScanAngles[a.angle]
}

func (a *Avoider) turnReached(in AvoidInput) bool {
	if !a.cfg.UseYaw || !in.HasIMU {
		return false
	}
	return YawReached(in.YawCentiDeg-a.startYawCenti,
		a.turnTargetCenti, a.cfg.YawToleranceCenti, a.turnLeft)
}

func (a *Avoider) turnDurationMs() int64 {
	switch a.turnTargetCenti {
	case 4500:
		return a.cfg.Turn45Ms
	case 18000:
		return a.cfg.Turn180Ms
	default:
		return a.cfg.Turn90Ms
	}
}

// Update 推进状态机。每次调用最多返回一个 20ms 控制周期的输出。
func (a *Avoider) Update(in AvoidInput) AvoidOutput {
	out := AvoidOutput{State: a.state, SonarAngle: a.currentScanAngle()}

	switch a.state {
	case AvoidIdle:
		out.SonarAngle = 90
		out.Throttle = Clamp100(int32(in.BaseThrottle))
		if in.IRLeft || in.IRRight ||
			(in.DistanceMM >= 0 && in.DistanceMM < a.cfg.ThresholdMM) {
			a.state = AvoidStop
			a.phaseMs = in.NowMs
			a.angle = 0
			a.dists = [AvoidScanCount]int32{-1, -1, -1, -1}
			out.Throttle = 0
			out.Turn = 0
			out.State = a.state
		}
		return out

	case AvoidStop:
		out.Throttle = 0
		out.Turn = 0
		out.SonarAngle = a.cfg.ScanAngles[0]
		a.state = AvoidScanServo
		a.angle = 0
		a.phaseMs = in.NowMs
		out.State = a.state
		return out

	case AvoidScanServo:
		out.SonarAngle = a.cfg.ScanAngles[a.angle]
		a.scanSeq = in.SampleSeq
		a.state = AvoidSettle
		a.phaseMs = in.NowMs
		out.State = a.state
		return out

	case AvoidSettle:
		out.SonarAngle = a.cfg.ScanAngles[a.angle]
		if in.NowMs-a.phaseMs >= a.cfg.SettleMs {
			a.state = AvoidMeasure
			a.phaseMs = in.NowMs
		}
		out.State = a.state
		return out

	case AvoidMeasure:
		out.SonarAngle = a.cfg.ScanAngles[a.angle]
		got := false
		if in.SampleSeq != a.scanSeq && in.DistanceMM >= 0 {
			a.dists[a.angle] = in.DistanceMM
			got = true
		} else if in.NowMs-a.phaseMs >= a.cfg.MeasureTimeoutMs {
			a.dists[a.angle] = 999
			got = true
		}
		if got {
			a.angle++
			if a.angle >= AvoidScanCount {
				a.state = AvoidDecide
			} else {
				a.state = AvoidScanServo
			}
			a.phaseMs = in.NowMs
		}
		out.State = a.state
		return out

	case AvoidDecide:
		choice := ChooseDirection(a.dists, in.IRLeft, in.IRRight, a.cfg)
		a.turnLeft = choice.TurnLeft
		a.turnTargetCenti = choice.TargetCentiDeg
		a.startYawCenti = in.YawCentiDeg
		a.state = AvoidTurn
		a.phaseMs = in.NowMs
		out.State = a.state
		out.TurnLeft = a.turnLeft
		return out

	case AvoidTurn:
		out.TurnLeft = a.turnLeft
		if a.cfg.TurnMode == TurnTank {
			out.Throttle = 0
			out.Turn = 0
		} else {
			out.Throttle = a.cfg.ArcThrottle
			out.Turn = 100
			if a.turnLeft {
				out.Turn = -100
			}
		}
		if a.turnReached(in) || in.NowMs-a.phaseMs >= a.turnDurationMs() {
			a.state = AvoidSettleAfterTurn
			a.phaseMs = in.NowMs
			out.Throttle = 0
			out.Turn = 0
		}
		out.State = a.state
		return out

	case AvoidSettleAfterTurn:
		out.Throttle = 0
		out.Turn = 0
		out.SonarAngle = 90
		if in.NowMs-a.phaseMs >= a.cfg.SettleAfterTurnMs {
			a.state = AvoidCooldown
			a.phaseMs = in.NowMs
		}
		out.State = a.state
		return out

	case AvoidCooldown:
		out.Throttle = Clamp100(int32(in.BaseThrottle))
		out.Turn = 0
		out.SonarAngle = 90
		if in.NowMs-a.phaseMs >= a.cfg.CooldownMs {
			a.state = AvoidIdle
			out.Done = true
		}
		out.State = a.state
		return out

	default:
		a.Reset()
		out.State = AvoidIdle
		out.SonarAngle = 90
		return out
	}
}
```

- [ ] **Step 4: 运行测试确认通过**

Run: `gofmt -w pkg/car/avoid.go pkg/car/avoid_test.go && go test ./pkg/car -v`
Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add pkg/car/avoid.go pkg/car/avoid_test.go
git commit -m "feat(car): add avoidance direction and non-blocking state machine"
```

---

## Task 7: 修复 L298N 哨兵与循迹掩码

**Files:**
- Modify: `sensor/motor/l298n.go`
- Modify: `sensor/tracking/track.go`

**Interfaces:**
- Consumes: `pkg/car.NormalizeMotorSpeed`。
- Produces:
  - `L298N.SetSingleMotor` 不再忽略 `-1` 速度。
  - `Tracker.GetMask() uint16`，bit0..bit4 对应 5 路循迹，低电平为 1。

- [ ] **Step 1: 修改 `sensor/motor/l298n.go`**

将 `SetSingleMotor` 整体替换为：

```go
func (m *L298N) SetSingleMotor(speed int16, p1, p2 machine.Pin, ch uint8) {
	dir, mag := car.NormalizeMotorSpeed(speed)
	switch dir {
	case 1:
		p1.High()
		p2.Low()
	case -1:
		p1.Low()
		p2.High()
	default:
		p1.Low()
		p2.Low()
	}

	top := m.pwm.Top()
	val := uint32(mag) * top / 100
	m.pwm.Set(ch, val)
}
```

并在 import 块加入：

```go
"github.com/zombie-k/tinygo/pkg/car"
```

删除原来的 `if 0xFFFF == uint16(speed) { return }` 与 `speed > 100 / speed < -100` 块。

- [ ] **Step 2: 修改 `sensor/tracking/track.go`**

在 `GetPinState` 前加入：

```go
// GetMask 返回 5 路循迹的位掩码，bit0..bit4 对应引脚 0..4。
// 低电平表示压线/触发，置 1。
func (t *Tracker) GetMask() uint16 {
	var mask uint16
	for i := range t.pins {
		if !t.pins[i].Get() {
			mask |= 1 << uint(i)
		}
	}
	return mask
}
```

- [ ] **Step 3: 运行纯逻辑测试与两车编译**

Run:

```bash
gofmt -w sensor/motor/l298n.go sensor/tracking/track.go
go test ./pkg/car -v
tinygo build -target=bluepill -size short -o /tmp/arcade_before_refactor.elf ./app/stm32/arcade
tinygo build -target=bluepill -size short -o /tmp/akeman_before_refactor.elf ./app/stm32/akeman
```

Expected: 测试 PASS；两车编译通过；记录尺寸。

- [ ] **Step 4: 提交**

```bash
git add sensor/motor/l298n.go sensor/tracking/track.go
git commit -m "fix(motor): remove -1 speed sentinel; add tracker mask"
```

---

## Task 8: 新协议 `pkg/protocol`

**Files:**
- Create: `pkg/protocol/protocol.go`
- Test: `pkg/protocol/protocol_test.go`

**Interfaces:**
- Consumes: `encoding/binary`。
- Produces:
  - 帧常量：`Sync0=0xAA`、`Sync1=0x55`、`Version=0x01`、`Tail=0xED`、`MaxPayload=32`、`MaxFrameLen=42`
  - 类型：`TypeReq=1`、`TypeRsp=2`、`TypeEvt=3`
  - 设备：`DevSystem=0`、`DevChassis=1`、`DevSteering=2`、`DevSonar=3`、`DevTracker=4`、`DevIMU=5`
  - 结果：`ResultOK=0`、`ResultBadFrame=1`、`ResultBadCmd=2`、`ResultBadArg=3`、`ResultBusy=4`、`ResultNotReady=5`
  - 标志位：`FlagReady`、`FlagPS2`、`FlagAvoiding`、`FlagObstacle`、`FlagIMU`、`FlagLineActive`、`FlagLink`、`FlagError`
  - `type Packet struct`
  - `func NewPacket(typ, dev, cmd, seq uint8, payload []byte) Packet`
  - `func (p *Packet) Encode(dst []byte) int`
  - `func CRC8(data []byte) byte`
  - `type Parser`、`func NewParser() *Parser`、`func (p *Parser) Feed(b byte) (Packet, bool)`
  - `type Telemetry struct`
  - `func (t Telemetry) Payload() [16]byte`
  - `func ParseTelemetry(p Packet) (Telemetry, bool)`
  - `func NewTelemetryPacket(seq uint8, t Telemetry) Packet`

- [ ] **Step 1: 写失败测试**

```go
package protocol

import (
	"bytes"
	"testing"
)

func TestCRC8Known(t *testing.T) {
	data := []byte{0x01, 0x01, 0x00, 0x01, 0x01, 0x00}
	if got := CRC8(data); got != 0x35 {
		t.Fatalf("CRC8 = 0x%02X, want 0x35", got)
	}
}

func TestEncodePingGoldenFrame(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 1, nil)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	want := []byte{0xAA, 0x55, 0x01, 0x01, 0x00, 0x01, 0x01, 0x00, 0x35, 0xED}
	if n != len(want) || !bytes.Equal(buf[:n], want) {
		t.Fatalf("frame = % X, want % X", buf[:n], want)
	}
}

func TestParserRoundTrip(t *testing.T) {
	payload := []byte{1, 2, 3, 4}
	p := NewPacket(TypeReq, DevChassis, CmdChassisSetDrive, 7, payload)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	parser := NewParser()
	var got Packet
	var ok bool
	for i := 0; i < n; i++ {
		if got, ok = parser.Feed(buf[i]); ok {
			break
		}
	}
	if !ok {
		t.Fatal("packet not parsed")
	}
	if got.Type != p.Type || got.Dev != p.Dev || got.Cmd != p.Cmd ||
		got.Seq != p.Seq || got.Len != p.Len || !bytes.Equal(got.Payload[:got.Len], payload) {
		t.Fatalf("roundtrip mismatch: %+v", got)
	}
}

func TestParserResync(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 9, nil)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	stream := append([]byte{0x00, 0xAA, 0xFF, 0xAA}, buf[:n]...)
	parser := NewParser()
	for _, b := range stream {
		if got, ok := parser.Feed(b); ok {
			if got.Seq != 9 || got.Cmd != CmdSystemPing {
				t.Fatalf("unexpected packet: %+v", got)
			}
			return
		}
	}
	t.Fatal("did not resync")
}

func TestParserBadCRC(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 1, nil)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	buf[n-2] ^= 0xFF
	parser := NewParser()
	for i := 0; i < n; i++ {
		if _, ok := parser.Feed(buf[i]); ok {
			t.Fatal("corrupted frame accepted")
		}
	}
}

func TestParserBadTail(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 1, nil)
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	buf[n-1] = 0x00
	parser := NewParser()
	for i := 0; i < n; i++ {
		if _, ok := parser.Feed(buf[i]); ok {
			t.Fatal("bad tail accepted")
		}
	}
}

func TestEncodeSmallBuffer(t *testing.T) {
	p := NewPacket(TypeReq, DevSystem, CmdSystemPing, 1, nil)
	var buf [4]byte
	if n := p.Encode(buf[:]); n != 0 {
		t.Fatalf("Encode small buffer = %d, want 0", n)
	}
}

func TestTelemetryRoundTrip(t *testing.T) {
	in := Telemetry{
		Mode:         2,
		Flags:        FlagReady | FlagPS2 | FlagAvoiding,
		Throttle:     -35,
		Turn:         42,
		DistanceMM:   1234,
		IRMask:       0x0003,
		TrackerMask:  0x0011,
		YawCentiDeg:  -9000,
		SpeedL:       12,
		SpeedR:       -8,
	}
	p := NewTelemetryPacket(5, in)
	if p.Type != TypeEvt || p.Dev != DevSystem || p.Cmd != EvtTelemetry {
		t.Fatalf("telemetry header: %+v", p)
	}
	var buf [MaxFrameLen]byte
	n := p.Encode(buf[:])
	parser := NewParser()
	var got Packet
	var ok bool
	for i := 0; i < n; i++ {
		if got, ok = parser.Feed(buf[i]); ok {
			break
		}
	}
	if !ok {
		t.Fatal("telemetry not parsed")
	}
	out, ok := ParseTelemetry(got)
	if !ok {
		t.Fatal("ParseTelemetry failed")
	}
	if out != in {
		t.Fatalf("telemetry mismatch:\n got %+v\nwant %+v", out, in)
	}
}

func TestParseTelemetryShort(t *testing.T) {
	if _, ok := ParseTelemetry(NewPacket(TypeEvt, DevSystem, EvtTelemetry, 1, []byte{1, 2})); ok {
		t.Fatal("short telemetry accepted")
	}
}
```

- [ ] **Step 2: 运行测试确认失败**

Run: `go test ./pkg/protocol -v`
Expected: FAIL，包不存在。

- [ ] **Step 3: 实现 `pkg/protocol/protocol.go`**

```go
package protocol

import "encoding/binary"

const (
	Sync0    = 0xAA
	Sync1    = 0x55
	Version  = 0x01
	Tail     = 0xED
	MaxPayload = 32

	FrameOverhead = 10
	MaxFrameLen   = FrameOverhead + MaxPayload
	InvalidDistance = 0xFFFF
)

const (
	TypeReq uint8 = 0x01
	TypeRsp uint8 = 0x02
	TypeEvt uint8 = 0x03
)

const (
	DevSystem   uint8 = 0x00
	DevChassis  uint8 = 0x01
	DevSteering uint8 = 0x02
	DevSonar    uint8 = 0x03
	DevTracker  uint8 = 0x04
	DevIMU      uint8 = 0x05
)

const (
	CmdSystemStop uint8 = 0x00
	CmdSystemPing uint8 = 0x01
	CmdSystemStatus uint8 = 0x02
	CmdSystemSetMode uint8 = 0x10
	CmdSystemSetTelemetry uint8 = 0x11
	CmdSystemSetReady uint8 = 0x12
	CmdSystemReset uint8 = 0xFF
)

const (
	CmdChassisStop    uint8 = 0x00
	CmdChassisSetDrive uint8 = 0x01
	CmdChassisSetWheel uint8 = 0x02
	CmdChassisSetPID   uint8 = 0x03
	CmdChassisSetLevel uint8 = 0x04
)

const (
	CmdSteeringSetAngle uint8 = 0x01
	CmdSteeringSetPulse uint8 = 0x02
	CmdSteeringCenter   uint8 = 0x03
)

const (
	CmdSonarRead          uint8 = 0x01
	CmdSonarSetServoAngle uint8 = 0x02
)

const (
	CmdTrackerRead uint8 = 0x01
)

const (
	CmdIMUReadYaw uint8 = 0x01
	CmdIMUResetYaw uint8 = 0x02
)

const (
	EvtTelemetry uint8 = 0x20
	EvtObstacle  uint8 = 0x21
	EvtModeChanged uint8 = 0x22
	EvtError       uint8 = 0x23
)

const (
	ResultOK       uint8 = 0
	ResultBadFrame uint8 = 1
	ResultBadCmd   uint8 = 2
	ResultBadArg   uint8 = 3
	ResultBusy     uint8 = 4
	ResultNotReady uint8 = 5
)

const (
	FlagReady      uint8 = 1 << 0
	FlagPS2        uint8 = 1 << 1
	FlagAvoiding   uint8 = 1 << 2
	FlagObstacle   uint8 = 1 << 3
	FlagIMU        uint8 = 1 << 4
	FlagLineActive uint8 = 1 << 5
	FlagLink       uint8 = 1 << 6
	FlagError      uint8 = 1 << 7
)

// Packet 是一帧协议数据，Payload 为定长数组以避免堆分配。
type Packet struct {
	Type    uint8
	Dev     uint8
	Cmd     uint8
	Seq     uint8
	Len     uint8
	Payload [MaxPayload]byte
}

// NewPacket 构造数据包，payload 超过 32 字节会被截断。
func NewPacket(typ, dev, cmd, seq uint8, payload []byte) Packet {
	p := Packet{Type: typ, Dev: dev, Cmd: cmd, Seq: seq}
	n := len(payload)
	if n > MaxPayload {
		n = MaxPayload
	}
	p.Len = uint8(n)
	copy(p.Payload[:], payload[:n])
	return p
}

func crc8Update(crc, b byte) byte {
	crc ^= b
	for i := 0; i < 8; i++ {
		if crc&0x80 != 0 {
			crc = (crc << 1) ^ 0x07
		} else {
			crc <<= 1
		}
	}
	return crc
}

// CRC8 计算 CRC-8/ATM（多项式 0x07，初值 0）。
func CRC8(data []byte) byte {
	var crc byte
	for _, b := range data {
		crc = crc8Update(crc, b)
	}
	return crc
}

func packetCRC(p Packet) byte {
	crc := crc8Update(0, Version)
	crc = crc8Update(crc, p.Type)
	crc = crc8Update(crc, p.Dev)
	crc = crc8Update(crc, p.Cmd)
	crc = crc8Update(crc, p.Seq)
	crc = crc8Update(crc, p.Len)
	for i := 0; i < int(p.Len); i++ {
		crc = crc8Update(crc, p.Payload[i])
	}
	return crc
}

// Encode 把数据包写入 dst，返回字节数；dst 太小返回 0。
func (p *Packet) Encode(dst []byte) int {
	if p.Len > MaxPayload {
		return 0
	}
	n := FrameOverhead + int(p.Len)
	if len(dst) < n {
		return 0
	}
	dst[0] = Sync0
	dst[1] = Sync1
	dst[2] = Version
	dst[3] = p.Type
	dst[4] = p.Dev
	dst[5] = p.Cmd
	dst[6] = p.Seq
	dst[7] = p.Len
	copy(dst[8:], p.Payload[:p.Len])
	dst[8+int(p.Len)] = packetCRC(*p)
	dst[9+int(p.Len)] = Tail
	return n
}

const (
	psSync0 = iota
	psSync1
	psVersion
	psType
	psDev
	psCmd
	psSeq
	psLen
	psPayload
	psCRC
	psTail
)

// Parser 是逐字节协议解析器，可在 goroutine 中复用。
type Parser struct {
	state uint8
	pkt   Packet
	idx   int
	crc   byte
}

func NewParser() *Parser {
	return &Parser{state: psSync0}
}

func (p *Parser) reset(b byte) {
	p.state = psSync0
	if b == Sync0 {
		p.state = psSync1
	}
}

// Feed 输入一个字节；返回完整且校验通过的数据包。
func (p *Parser) Feed(b byte) (Packet, bool) {
	switch p.state {
	case psSync0:
		if b == Sync0 {
			p.state = psSync1
		}
	case psSync1:
		if b == Sync1 {
			p.pkt = Packet{}
			p.state = psVersion
		} else if b != Sync0 {
			p.state = psSync0
		}
	case psVersion:
		if b != Version {
			p.reset(b)
			return Packet{}, false
		}
		p.state = psType
	case psType:
		p.pkt.Type = b
		p.state = psDev
	case psDev:
		p.pkt.Dev = b
		p.state = psCmd
	case psCmd:
		p.pkt.Cmd = b
		p.state = psSeq
	case psSeq:
		p.pkt.Seq = b
		p.state = psLen
	case psLen:
		if b > MaxPayload {
			p.reset(b)
			return Packet{}, false
		}
		p.pkt.Len = b
		p.idx = 0
		if b == 0 {
			p.state = psCRC
		} else {
			p.state = psPayload
		}
	case psPayload:
		p.pkt.Payload[p.idx] = b
		p.idx++
		if p.idx >= int(p.pkt.Len) {
			p.state = psCRC
		}
	case psCRC:
		p.crc = b
		p.state = psTail
	case psTail:
		if b == Tail && p.crc == packetCRC(p.pkt) {
			pkt := p.pkt
			p.state = psSync0
			return pkt, true
		}
		p.reset(b)
	}
	return Packet{}, false
}

// Telemetry 是遥测载荷的 Go 结构。
type Telemetry struct {
	Mode        uint8
	Flags       uint8
	Throttle    int8
	Turn        int8
	DistanceMM  uint16
	IRMask      uint16
	TrackerMask uint16
	YawCentiDeg int16
	SpeedL      int16
	SpeedR      int16
}

// Payload 把遥测编码为 16 字节大端载荷。
func (t Telemetry) Payload() [16]byte {
	var p [16]byte
	p[0] = t.Mode
	p[1] = t.Flags
	p[2] = byte(t.Throttle)
	p[3] = byte(t.Turn)
	binary.BigEndian.PutUint16(p[4:6], t.DistanceMM)
	binary.BigEndian.PutUint16(p[6:8], t.IRMask)
	binary.BigEndian.PutUint16(p[8:10], t.TrackerMask)
	binary.BigEndian.PutUint16(p[10:12], uint16(t.YawCentiDeg))
	binary.BigEndian.PutUint16(p[12:14], uint16(t.SpeedL))
	binary.BigEndian.PutUint16(p[14:16], uint16(t.SpeedR))
	return p
}

// NewTelemetryPacket 构造 EVT/System/Telemetry 帧。
func NewTelemetryPacket(seq uint8, t Telemetry) Packet {
	p := t.Payload()
	return NewPacket(TypeEvt, DevSystem, EvtTelemetry, seq, p[:])
}

// ParseTelemetry 解析 16 字节遥测载荷。
func ParseTelemetry(p Packet) (Telemetry, bool) {
	if p.Len < 16 {
		return Telemetry{}, false
	}
	return Telemetry{
		Mode:        p.Payload[0],
		Flags:       p.Payload[1],
		Throttle:    int8(p.Payload[2]),
		Turn:        int8(p.Payload[3]),
		DistanceMM:  binary.BigEndian.Uint16(p.Payload[4:6]),
		IRMask:      binary.BigEndian.Uint16(p.Payload[6:8]),
		TrackerMask: binary.BigEndian.Uint16(p.Payload[8:10]),
		YawCentiDeg: int16(binary.BigEndian.Uint16(p.Payload[10:12])),
		SpeedL:      int16(binary.BigEndian.Uint16(p.Payload[12:14])),
		SpeedR:      int16(binary.BigEndian.Uint16(p.Payload[14:16])),
	}, true
}
```

- [ ] **Step 4: 运行测试确认通过**

Run: `gofmt -w pkg/protocol/protocol.go pkg/protocol/protocol_test.go && go test ./pkg/protocol -v`
Expected: PASS。

- [ ] **Step 5: 提交**

```bash
git add pkg/protocol/protocol.go pkg/protocol/protocol_test.go
git commit -m "feat(protocol): add v1 framed protocol with CRC-8 and telemetry"
```

---

## Task 9: 重构 arcade 入口

**Files:**
- Create: `app/stm32/arcade/config.go`
- Create: `app/stm32/arcade/main.go`
- Delete: `app/stm32/arcade/car.go`

**Interfaces:**
- Consumes: `pkg/car`、`pkg/protocol`、`pkg/tool.BoolStr`、`sensor/tracking.GetMask`、L298N 修复。
- Produces: 可独立编译/烧录的 arcade 固件；新协议请求/响应/遥测；单 10ms 调度；手动/循迹/Link 模式。

- [ ] **Step 1: 写 `app/stm32/arcade/config.go`**

```go
package main

import (
	"time"

	"github.com/zombie-k/tinygo/pkg/car"
)

// Config 是 arcade 的可调参数。
type Config struct {
	Servo                     car.ServoConfig
	UltrasonicChannel         uint8
	PeriodNs                  uint64
	MaxLevel                  int16
	LevelStep                 int16
	SteeringGainPct           int16
	ManualObstacleThrottleCap int16
	Tracker                   car.TrackerConfig
	LinkTimeout               time.Duration
	StopOnLinkLoss            bool
}

var defaultConfig = Config{
	Servo: car.ServoConfig{
		MinPulseNs:     500_000,
		MaxPulseNs:     2_500_000,
		PeriodUs:       20_000,
		TickResolution: 4096,
	},
	UltrasonicChannel:         1,
	PeriodNs:                  20_000_000,
	MaxLevel:                  90,
	LevelStep:                 10,
	SteeringGainPct:           100,
	ManualObstacleThrottleCap: 30,
	Tracker: car.TrackerConfig{
		MaxTurnMin:  30,
		MaxTurnMax:  100,
		TurnPerLevel: 2,
		PID: car.PIDConfig{
			Kp:          300,
			Ki:          0,
			Kd:          800,
			MaxIntegral: 100000,
		},
	},
	LinkTimeout:    500 * time.Millisecond,
	StopOnLinkLoss: true,
}
```

- [ ] **Step 2: 写 `app/stm32/arcade/main.go`**

```go
package main

import (
	"encoding/binary"
	"time"

	"github.com/zombie-k/tinygo/pkg/car"
	"github.com/zombie-k/tinygo/pkg/display"
	"github.com/zombie-k/tinygo/pkg/dwt"
	"github.com/zombie-k/tinygo/pkg/encoder"
	"github.com/zombie-k/tinygo/pkg/pid"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/remote"
	"github.com/zombie-k/tinygo/pkg/tool"
	"github.com/zombie-k/tinygo/sensor/motor"
	"github.com/zombie-k/tinygo/sensor/tracking"
	"github.com/zombie-k/tinygo/sensor/ultrasonic"
	"machine"
	"tinygo.org/x/drivers/pca9685"
)

var (
	uart = machine.UART1
	led  = machine.LED
	i2c  = machine.I2C1

	PWMA = machine.PB8
	PWMB = machine.PB9
	AIN1 = machine.PB15
	AIN2 = machine.PB14
	BIN1 = machine.PB13
	BIN2 = machine.PB12

	EncLA = machine.PA6
	EncLB = machine.PA7
	EncRA = machine.PA1
	EncRB = machine.PA0

	trig = machine.PB10
	echo = machine.PB11

	clk = machine.PA5
	sel = machine.PA4
	cmd = machine.PA3
	dat = machine.PA2

	tracking1 = machine.PA15
	tracking2 = machine.PB3
	tracking3 = machine.PB4
	tracking4 = machine.PB5
	tracking5 = machine.PC14
)

type app struct {
	cfg Config

	driver *motor.L298N
	oled   *display.OLED
	servos pca9685.Dev
	encL   *encoder.HardwareEncoder
	encR   *encoder.HardwareEncoder
	tracker *tracking.Tracker
	ps2     *remote.PlayStation
	trackerPID *pid.Controller

	mode  car.Mode
	ready bool
	conn  bool
	level int16
	stickY int16
	stickX int16

	throttle int16
	turn     int16
	trkErr   int32
	dist     int32
	speedL   int16
	speedR   int16

	linkThrottle int16
	linkTurn     int16
	lastLink     time.Time

	telemetrySeq uint8
	uartCmd      chan protocol.Packet
}

func main() {
	time.Sleep(time.Second)
	a := &app{cfg: defaultConfig, dist: -1}
	a.setup()
	go a.uartReceiver()

	ticker := time.NewTicker(10 * time.Millisecond)
	defer ticker.Stop()
	tick := 0
	for now := range ticker.C {
		tick++
		a.handleUART(now)
		if tick%5 == 0 {
			a.pollPS2()
			if d := ultrasonic.GetDistance(); d >= 0 {
				a.dist = d
			}
			ultrasonic.Trigger()
		}
		if tick%2 == 0 {
			a.control(now)
		}
		if tick%10 == 0 {
			a.sendTelemetry()
		}
		if tick%25 == 0 {
			a.draw()
		}
	}
}

func (a *app) setup() {
	tool.DisableJTAG()

	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	dwt.Enable()

	display.RecoverI2C(machine.PB6, machine.PB7)
	time.Sleep(50 * time.Millisecond)
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})

	a.servos = pca9685.New(i2c, 0x40)
	a.servos.Configure(pca9685.PWMConfig{Period: a.cfg.PeriodNs})

	a.oled = display.NewOLED(i2c, 0x3C)
	a.oled.ShowLine(0, "System Init...")
	a.oled.Display()

	a.driver = motor.NewL298N(machine.TIM4, PWMA, PWMB, AIN1, AIN2, BIN1, BIN2)
	a.driver.Stop()

	a.encL = encoder.NewHardwareEncoder(3, EncLA, EncLB)
	a.encR = encoder.NewHardwareEncoder(2, EncRA, EncRB)

	ultrasonic.Register(trig, echo)
	ultrasonic.Trigger()

	a.tracker = tracking.NewTracker(tracking1, tracking2, tracking3, tracking4, tracking5)
	a.trackerPID = pid.New(a.cfg.Tracker.PID.Kp, a.cfg.Tracker.PID.Ki, a.cfg.Tracker.PID.Kd)
	a.trackerPID.SetMaxIntegral(a.cfg.Tracker.PID.MaxIntegral)

	a.ps2 = remote.NewPlayStation(clk, sel, cmd, dat)
	a.initPS2()

	a.mode = car.ModeManual
	a.uartCmd = make(chan protocol.Packet, 4)
	a.setServoAngle(a.cfg.UltrasonicChannel, 90)
}

func (a *app) initPS2() {
	for i := 0; i < 6; i++ {
		if a.ps2.ConfigGamepad(false, true) == 0 {
			return
		}
		time.Sleep(500 * time.Millisecond)
	}
	if a.oled != nil {
		a.oled.ShowLine(1, "No PS2")
		a.oled.Display()
	}
}

func (a *app) pollPS2() {
	if !a.ps2.ReadGamepad(false, 0) {
		a.conn = false
		led.High()
		if a.mode != car.ModeLink && (a.cfg.StopOnLinkLoss || a.mode == car.ModeManual) {
			a.ready = false
		}
		return
	}

	a.conn = true
	led.Low()

	if a.ps2.ButtonPressed(remote.PSB_L1) {
		a.mode = car.ModeManual
	}
	if a.ps2.ButtonPressed(remote.PSB_L2) {
		a.mode = car.ModeTracker
		a.trackerPID.Reset()
	}
	if a.ps2.ButtonPressed(remote.PSB_START) {
		a.ready = !a.ready
	}
	if a.ps2.ButtonPressed(remote.PSB_SELECT) {
		a.ready = false
	}
	if a.ps2.ButtonPressed(remote.PSB_TRIANGLE) {
		a.level += a.cfg.LevelStep
		if a.level > a.cfg.MaxLevel {
			a.level = a.cfg.MaxLevel
		}
	}
	if a.ps2.ButtonPressed(remote.PSB_CROSS) {
		a.level -= a.cfg.LevelStep
		if a.level < 0 {
			a.level = 0
		}
	}
	if a.ps2.Button(remote.PSB_R1) || a.ps2.Button(remote.PSB_R2) {
		a.level = 0
	}

	a.stickY = -a.ps2.GetStick(remote.PSS_RY)
	a.stickX = a.ps2.GetStick(remote.PSS_LX)
}

func (a *app) control(now time.Time) {
	if !a.ready {
		a.driver.SetSpeed(0, 0)
		return
	}

	switch a.mode {
	case car.ModeManual:
		a.throttle, a.turn = car.ManualOutput(a.stickY, a.stickX, false, car.ManualConfig{
			Level:               a.level,
			SteeringGainPct:     a.cfg.SteeringGainPct,
			ObstacleThrottleCap: a.cfg.ManualObstacleThrottleCap,
		})
	case car.ModeTracker:
		a.trkErr = a.tracker.GetErrors()
		a.throttle, a.turn = car.TrackerOutput(a.trkErr, a.level, a.trackerPID, a.cfg.Tracker)
	case car.ModeLink:
		if now.Sub(a.lastLink) > a.cfg.LinkTimeout {
			a.mode = car.ModeManual
			a.ready = false
			a.throttle = 0
			a.turn = 0
		} else {
			a.throttle, a.turn = car.LinkOutput(a.linkThrottle, a.linkTurn)
		}
	default:
		a.mode = car.ModeManual
		a.ready = false
		a.throttle = 0
		a.turn = 0
	}

	if !a.ready {
		a.driver.SetSpeed(0, 0)
		return
	}
	left, right := car.ArcadeMix(a.throttle, a.turn)
	a.driver.SetSpeed(left, right)
}

func (a *app) sendTelemetry() {
	a.telemetrySeq++
	a.speedL = int16(a.encL.Get())
	a.speedR = int16(a.encR.Get())

	t := a.currentTelemetry()
	p := protocol.NewTelemetryPacket(a.telemetrySeq, t)
	var buf [protocol.MaxFrameLen]byte
	if n := p.Encode(buf[:]); n > 0 {
		uart.Write(buf[:n])
	}
}

func (a *app) currentTelemetry() protocol.Telemetry {
	flags := uint8(0)
	if a.ready {
		flags |= protocol.FlagReady
	}
	if a.conn {
		flags |= protocol.FlagPS2
	}
	if a.mode == car.ModeLink {
		flags |= protocol.FlagLink
	}
	trackerMask := a.tracker.GetMask()
	if trackerMask != 0 {
		flags |= protocol.FlagLineActive
	}

	dist := uint16(protocol.InvalidDistance)
	if a.dist >= 0 && a.dist <= 65534 {
		dist = uint16(a.dist)
	}

	return protocol.Telemetry{
		Mode:        uint8(a.mode),
		Flags:       flags,
		Throttle:    int8(a.throttle),
		Turn:        int8(a.turn),
		DistanceMM:  dist,
		IRMask:      0,
		TrackerMask: trackerMask,
		YawCentiDeg: 0,
		SpeedL:      a.speedL,
		SpeedR:      a.speedR,
	}
}

func (a *app) draw() {
	a.oled.Clear()
	a.oled.ShowLine(0, "Arcade M:"+tool.Itoa(int(a.mode)))
	a.oled.ShowLine(1, "Conn:"+tool.BoolStr(a.conn)+" Rdy:"+tool.BoolStr(a.ready))
	a.oled.ShowLine(2, "Dist:"+tool.Itoa(int(a.dist)))
	a.oled.ShowLine(3, "Thr:"+tool.Itoa(int(a.throttle))+" Turn:"+tool.Itoa(int(a.turn)))
	a.oled.ShowLine(4, "Lvl:"+tool.Itoa(int(a.level)))
	a.oled.ShowLine(5, "Err:"+tool.Itoa(int(a.trkErr)))
	a.oled.ShowLine(6, "T:"+a.tracker.GetPinState())
	a.oled.Display()
}

func (a *app) uartReceiver() {
	parser := protocol.NewParser()
	for {
		if uart.Buffered() > 0 {
			b, err := uart.ReadByte()
			if err != nil {
				time.Sleep(time.Millisecond)
				continue
			}
			if p, ok := parser.Feed(b); ok {
				select {
				case a.uartCmd <- p:
				default:
				}
			}
		} else {
			time.Sleep(time.Millisecond)
		}
	}
}

func (a *app) handleUART(now time.Time) {
	for {
		select {
		case p := <-a.uartCmd:
			a.execute(p, now)
		default:
			return
		}
	}
}

func (a *app) execute(p protocol.Packet, now time.Time) {
	switch p.Dev {
	case protocol.DevSystem:
		switch p.Cmd {
		case protocol.CmdSystemStop:
			a.ready = false
			a.throttle = 0
			a.turn = 0
		case protocol.CmdSystemPing:
		case protocol.CmdSystemStatus:
			t := a.currentTelemetry()
			pl := t.Payload()
			a.sendResponse(p, protocol.ResultOK, pl[:])
			return
		case protocol.CmdSystemSetMode:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			switch car.Mode(p.Payload[0]) {
			case car.ModeManual:
				a.mode = car.ModeManual
			case car.ModeTracker:
				a.mode = car.ModeTracker
				a.trackerPID.Reset()
			case car.ModeLink:
				a.mode = car.ModeLink
				a.ready = true
				a.lastLink = now
				a.linkThrottle = 0
				a.linkTurn = 0
			default:
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
		case protocol.CmdSystemSetTelemetry:
		case protocol.CmdSystemSetReady:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.ready = p.Payload[0] != 0
		case protocol.CmdSystemReset:
			a.ready = false
			a.mode = car.ModeManual
			a.throttle = 0
			a.turn = 0
			a.linkThrottle = 0
			a.linkTurn = 0
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevChassis:
		switch p.Cmd {
		case protocol.CmdChassisStop:
			a.ready = false
			a.throttle = 0
			a.turn = 0
		case protocol.CmdChassisSetDrive:
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			if a.mode != car.ModeLink {
				a.sendResponse(p, protocol.ResultNotReady, nil)
				return
			}
			a.linkThrottle = int16(int8(p.Payload[0]))
			a.linkTurn = int16(int8(p.Payload[1]))
			a.lastLink = now
		case protocol.CmdChassisSetWheel:
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			if a.mode != car.ModeLink {
				a.sendResponse(p, protocol.ResultNotReady, nil)
				return
			}
			left := int16(int8(p.Payload[0]))
			right := int16(int8(p.Payload[1]))
			a.linkThrottle, a.linkTurn = car.WheelToArcade(left, right)
			a.lastLink = now
		case protocol.CmdChassisSetPID:
			if p.Len < 6 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.trackerPID.Kp = int32(int16(binary.BigEndian.Uint16(p.Payload[0:2])))
			a.trackerPID.Ki = int32(int16(binary.BigEndian.Uint16(p.Payload[2:4])))
			a.trackerPID.Kd = int32(int16(binary.BigEndian.Uint16(p.Payload[4:6])))
		case protocol.CmdChassisSetLevel:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			lvl := int16(p.Payload[0])
			if lvl < 0 {
				lvl = 0
			}
			if lvl > a.cfg.MaxLevel {
				lvl = a.cfg.MaxLevel
			}
			a.level = lvl
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevSteering:
		switch p.Cmd {
		case protocol.CmdSteeringSetAngle:
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setServoAngle(p.Payload[0], int(p.Payload[1]))
		case protocol.CmdSteeringSetPulse:
			if p.Len < 3 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			pulseUs := int(binary.BigEndian.Uint16(p.Payload[1:3]))
			a.setServoPulse(p.Payload[0], pulseUs*1000)
		case protocol.CmdSteeringCenter:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setServoAngle(p.Payload[0], 90)
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevSonar:
		switch p.Cmd {
		case protocol.CmdSonarRead:
			var pl [2]byte
			d := uint16(protocol.InvalidDistance)
			if a.dist >= 0 && a.dist <= 65534 {
				d = uint16(a.dist)
			}
			binary.BigEndian.PutUint16(pl[:], d)
			a.sendResponse(p, protocol.ResultOK, pl[:])
			return
		case protocol.CmdSonarSetServoAngle:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setServoAngle(a.cfg.UltrasonicChannel, int(p.Payload[0]))
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevTracker:
		if p.Cmd != protocol.CmdTrackerRead {
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}
		var pl [4]byte
		binary.BigEndian.PutUint16(pl[0:2], uint16(int16(a.trkErr)))
		binary.BigEndian.PutUint16(pl[2:4], a.tracker.GetMask())
		a.sendResponse(p, protocol.ResultOK, pl[:])
		return

	default:
		a.sendResponse(p, protocol.ResultBadCmd, nil)
		return
	}

	a.sendResponse(p, protocol.ResultOK, nil)
}

func (a *app) sendResponse(req protocol.Packet, result uint8, payload []byte) {
	var data [protocol.MaxPayload]byte
	data[0] = result
	n := 1
	if len(payload) > 0 {
		n += copy(data[1:], payload)
	}
	resp := protocol.NewPacket(protocol.TypeRsp, req.Dev, req.Cmd, req.Seq, data[:n])
	var buf [protocol.MaxFrameLen]byte
	if size := resp.Encode(buf[:]); size > 0 {
		uart.Write(buf[:size])
	}
}

func (a *app) setServoPulse(ch uint8, pulseNs int) {
	a.servos.SetPhased(ch, 0, car.PulseToTick(pulseNs, a.cfg.Servo))
}

func (a *app) setServoAngle(ch uint8, angle int) {
	a.setServoPulse(ch, car.ServoAnglePulse(angle, a.cfg.Servo))
}
```

- [ ] **Step 3: 删除旧入口**

```bash
git rm app/stm32/arcade/car.go
```

- [ ] **Step 4: 格式化、测试、编译并记录尺寸**

Run:

```bash
gofmt -w app/stm32/arcade/main.go app/stm32/arcade/config.go
go test ./pkg/car ./pkg/protocol ./pkg/tool
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
```

Expected: 测试 PASS；编译成功。若出现未使用 import 或类型不匹配，按编译器提示修正，不得用空白标识符掩盖逻辑错误。

把 `-size short` 输出追加到 `docs/verification.md` 的“重构后阶段记录”。

- [ ] **Step 5: 提交**

```bash
git add app/stm32/arcade/main.go app/stm32/arcade/config.go docs/verification.md
git commit -m "refactor(arcade): rewrite entry with 10ms scheduler and v1 protocol"
```

---

## Task 10: 重构 akeman 入口（含 MPU 与自动避障）

**Files:**
- Create: `app/stm32/akeman/config.go`
- Create: `app/stm32/akeman/main.go`
- Delete: `app/stm32/akeman/car.go`
- Delete: `app/stm32/akeman/car.go.bak`
- Delete: `app/stm32/akeman/car.go.bak2`

**Interfaces:**
- Consumes: `pkg/car`（含 `Avoider`）、`pkg/protocol`、`sensor/mpu6050`、`device.SensorHub`、`pkg/tool.BoolStr`。
- Produces: 可独立编译/烧录的 akeman 固件；手动/循迹/自动/Link 四种模式；弧线避障（默认）与坦克式备选；MPU 偏航遥测。

- [ ] **Step 1: 写 `app/stm32/akeman/config.go`**

```go
package main

import (
	"time"

	"github.com/zombie-k/tinygo/pkg/car"
	"github.com/zombie-k/tinygo/sensor/mpu6050"
)

// Config 是 akeman 的可调参数。
type Config struct {
	Servo                     car.ServoConfig // 超声波舵机：0.5–2.5ms
	TurnServo                 car.ServoConfig // 前轮转向：1.166–1.833ms
	TurnChannel               uint8
	UltrasonicChannel         uint8
	PeriodNs                  uint64
	MaxLevel                  int16
	LevelStep                 int16
	SteeringGainPct           int16
	ManualObstacleThrottleCap int16
	Tracker                   car.TrackerConfig
	LinkTimeout               time.Duration
	StopOnLinkLoss            bool
	MPUYawAxis                uint8
	MPUYawSign                int32
	Avoid                     car.AvoidConfig
}

var defaultConfig = Config{
	Servo: car.ServoConfig{
		MinPulseNs:     500_000,
		MaxPulseNs:     2_500_000,
		PeriodUs:       20_000,
		TickResolution: 4096,
	},
	TurnServo: car.ServoConfig{
		MinPulseNs:     1_166_666,
		MaxPulseNs:     1_833_333,
		PeriodUs:       20_000,
		TickResolution: 4096,
	},
	TurnChannel:               0,
	UltrasonicChannel:         1,
	PeriodNs:                  20_000_000,
	MaxLevel:                  90,
	LevelStep:                 10,
	SteeringGainPct:           100,
	ManualObstacleThrottleCap: 30,
	Tracker: car.TrackerConfig{
		MaxTurnMin:   30,
		MaxTurnMax:   100,
		TurnPerLevel: 2,
		PID: car.PIDConfig{
			Kp:          300,
			Ki:          0,
			Kd:          800,
			MaxIntegral: 100000,
		},
	},
	LinkTimeout:    500 * time.Millisecond,
	StopOnLinkLoss: true,
	MPUYawAxis:     mpu6050.YawAxisY,
	MPUYawSign:     1,
	Avoid: car.AvoidConfig{
		ThresholdMM:          350,
		ScanAngles:           [4]int{180, 135, 45, 0},
		SettleMs:             300,
		MeasureTimeoutMs:     150,
		Prefer45HysteresisMM: 100,
		ArcThrottle:          60,
		TankSpeed:            50,
		Turn45Ms:             2500,
		Turn90Ms:             3000,
		Turn180Ms:            4000,
		YawToleranceCenti:    500,
		CooldownMs:           300,
		SettleAfterTurnMs:    300,
		UseYaw:               true,
		TurnMode:             car.TurnArc,
	},
}
```

- [ ] **Step 2: 写 `app/stm32/akeman/main.go`**

```go
package main

import (
	"encoding/binary"
	"time"

	"github.com/zombie-k/tinygo/pkg/car"
	"github.com/zombie-k/tinygo/pkg/device"
	"github.com/zombie-k/tinygo/pkg/display"
	"github.com/zombie-k/tinygo/pkg/dwt"
	"github.com/zombie-k/tinygo/pkg/encoder"
	"github.com/zombie-k/tinygo/pkg/pid"
	"github.com/zombie-k/tinygo/pkg/protocol"
	"github.com/zombie-k/tinygo/pkg/remote"
	"github.com/zombie-k/tinygo/pkg/tool"
	"github.com/zombie-k/tinygo/sensor/motor"
	"github.com/zombie-k/tinygo/sensor/mpu6050"
	"github.com/zombie-k/tinygo/sensor/tracking"
	"github.com/zombie-k/tinygo/sensor/ultrasonic"
	"machine"
	"tinygo.org/x/drivers/pca9685"
)

const (
	bitIRLeft  uint8 = 0
	bitIRRight uint8 = 1
)

var (
	uart = machine.UART1
	led  = machine.LED
	i2c  = machine.I2C1

	PWMA = machine.PB8
	PWMB = machine.PB9
	AIN1 = machine.PB15
	AIN2 = machine.PB14
	BIN1 = machine.PB13
	BIN2 = machine.PB12

	EncLA = machine.PA6
	EncLB = machine.PA7
	EncRA = machine.PA1
	EncRB = machine.PA0

	trig = machine.PB10
	echo = machine.PB11

	irLeft  = machine.PC15
	irRight = machine.PB1

	clk = machine.PA5
	sel = machine.PA4
	cmd = machine.PA3
	dat = machine.PA2

	tracking1 = machine.PA15
	tracking2 = machine.PB3
	tracking3 = machine.PB4
	tracking4 = machine.PB5
	tracking5 = machine.PC1
)

type app struct {
	cfg Config

	driver    *motor.L298N
	oled      *display.OLED
	servos    pca9685.Dev
	hub       *device.SensorHub
	encL      *encoder.HardwareEncoder
	encR      *encoder.HardwareEncoder
	tracker   *tracking.Tracker
	ps2       *remote.PlayStation
	trackerPID *pid.Controller
	mpu       *mpu6050.Dev
	avoider   *car.Avoider
	start     time.Time

	mode  car.Mode
	ready bool
	conn  bool
	level int16

	stickX    int16
	stickY    int16
	sonarStick int16

	throttle int16
	turn     int16
	trkErr   int32
	dist     int32
	distSeq  uint32
	yawCenti int32
	speedL   int16
	speedR   int16

	lastSonarPulse int

	linkThrottle int16
	linkTurn     int16
	lastLink     time.Time

	telemetrySeq uint8
	uartCmd      chan protocol.Packet
}

func main() {
	time.Sleep(time.Second)
	a := &app{cfg: defaultConfig, dist: -1, lastSonarPulse: -1}
	a.setup()
	go a.uartReceiver()

	ticker := time.NewTicker(10 * time.Millisecond)
	defer ticker.Stop()
	tick := 0
	for now := range ticker.C {
		tick++
		a.handleUART(now)
		if tick%5 == 0 {
			a.pollPS2()
			if d := ultrasonic.GetDistance(); d >= 0 {
				a.dist = d
				a.distSeq++
				a.hub.UpdateMeasures(d, -1, -1, -1)
			}
			ultrasonic.Trigger()
		}
		if tick%2 == 0 {
			a.updateIMU()
			a.control(now)
		}
		if tick%10 == 0 {
			a.sendTelemetry()
		}
		if tick%25 == 0 {
			a.draw()
		}
	}
}

func (a *app) setup() {
	tool.DisableJTAG()

	uart.Configure(machine.UARTConfig{BaudRate: 115200})
	led.Configure(machine.PinConfig{Mode: machine.PinOutput})
	led.High()

	dwt.Enable()

	display.RecoverI2C(machine.PB6, machine.PB7)
	time.Sleep(50 * time.Millisecond)
	i2c.Configure(machine.I2CConfig{
		Frequency: 400_000,
		SCL:       machine.PB6,
		SDA:       machine.PB7,
	})
	time.Sleep(200 * time.Millisecond)

	a.mpu = mpu6050.New(i2c)
	a.mpu.SetYawAxis(a.cfg.MPUYawAxis, a.cfg.MPUYawSign)
	uart.Write([]byte("[STM32] MPU6050: calibrating, keep still...\r\n"))
	time.Sleep(2 * time.Second)
	a.mpu.Calibrate()

	a.driver = motor.NewL298N(machine.TIM4, PWMA, PWMB, AIN1, AIN2, BIN1, BIN2)
	a.driver.Stop()
	a.encL = encoder.NewHardwareEncoder(3, EncLA, EncLB)
	a.encR = encoder.NewHardwareEncoder(2, EncRA, EncRB)

	a.servos = pca9685.New(i2c, 0x40)
	a.servos.Configure(pca9685.PWMConfig{Period: a.cfg.PeriodNs})

	a.oled = display.NewOLED(i2c, 0x3C)
	a.oled.ShowLine(0, "System Init...")
	a.oled.Display()

	ultrasonic.Register(trig, echo)
	ultrasonic.Trigger()

	a.hub = device.NewSensorHub()
	a.hub.RegisterDigital(irLeft, bitIRLeft, 1)
	a.hub.RegisterDigital(irRight, bitIRRight, 1)
	a.hub.EnableDigitalInterrupts()

	a.tracker = tracking.NewTracker(tracking1, tracking2, tracking3, tracking4, tracking5)
	a.trackerPID = pid.New(a.cfg.Tracker.PID.Kp, a.cfg.Tracker.PID.Ki, a.cfg.Tracker.PID.Kd)
	a.trackerPID.SetMaxIntegral(a.cfg.Tracker.PID.MaxIntegral)

	a.ps2 = remote.NewPlayStation(clk, sel, cmd, dat)
	a.avoider = car.NewAvoider(a.cfg.Avoid)
	a.initPS2()

	a.mode = car.ModeManual
	a.uartCmd = make(chan protocol.Packet, 4)
	a.start = time.Now()
	a.setServoAngle(a.cfg.UltrasonicChannel, 90)
	a.setServoPulse(a.cfg.TurnChannel, car.ServoTurnPulse(0, a.cfg.TurnServo))
}

func (a *app) initPS2() {
	for i := 0; i < 6; i++ {
		if a.ps2.ConfigGamepad(false, true) == 0 {
			return
		}
		time.Sleep(500 * time.Millisecond)
	}
	if a.oled != nil {
		a.oled.ShowLine(1, "No PS2")
		a.oled.Display()
	}
}

func (a *app) pollPS2() {
	if !a.ps2.ReadGamepad(false, 0) {
		a.conn = false
		led.High()
		if a.mode != car.ModeLink && (a.cfg.StopOnLinkLoss || a.mode == car.ModeManual) {
			a.ready = false
		}
		return
	}

	a.conn = true
	led.Low()

	if a.ps2.ButtonPressed(remote.PSB_L1) {
		a.mode = car.ModeManual
		a.avoider.Reset()
	}
	if a.ps2.ButtonPressed(remote.PSB_L2) {
		a.mode = car.ModeTracker
		a.trackerPID.Reset()
		a.avoider.Reset()
	}
	if a.ps2.ButtonPressed(remote.PSB_SQUARE) {
		a.mode = car.ModeAuto
		a.avoider.Reset()
	}
	if a.ps2.ButtonPressed(remote.PSB_START) {
		a.ready = !a.ready
	}
	if a.ps2.ButtonPressed(remote.PSB_SELECT) {
		a.ready = false
	}
	if a.ps2.ButtonPressed(remote.PSB_TRIANGLE) {
		a.level += a.cfg.LevelStep
		if a.level > a.cfg.MaxLevel {
			a.level = a.cfg.MaxLevel
		}
	}
	if a.ps2.ButtonPressed(remote.PSB_CROSS) {
		a.level -= a.cfg.LevelStep
		if a.level < 0 {
			a.level = 0
		}
	}
	if a.ps2.Button(remote.PSB_R1) || a.ps2.Button(remote.PSB_R2) {
		a.level = 0
	}

	a.stickY = -a.ps2.GetStick(remote.PSS_RY)
	a.stickX = a.ps2.GetStick(remote.PSS_LX)
	a.sonarStick = a.ps2.GetStick(remote.PSS_LY)
}

func (a *app) updateIMU() {
	if a.mpu == nil {
		return
	}
	a.mpu.Update()
	a.yawCenti = a.mpu.GetYawCentiDeg()
}

func (a *app) control(now time.Time) {
	if !a.ready {
		a.stop()
		return
	}

	switch a.mode {
	case car.ModeManual:
		irL, irR := a.irState()
		a.throttle, a.turn = car.ManualOutput(a.stickY, a.stickX, irL || irR, car.ManualConfig{
			Level:               a.level,
			SteeringGainPct:     a.cfg.SteeringGainPct,
			ObstacleThrottleCap: a.cfg.ManualObstacleThrottleCap,
		})
		a.applyAckermann(a.throttle, a.turn)
		a.setSonarPulse(car.ServoTurnPulse(a.sonarStick, a.cfg.Servo))
	case car.ModeTracker:
		a.trkErr = a.tracker.GetErrors()
		a.throttle, a.turn = car.TrackerOutput(a.trkErr, a.level, a.trackerPID, a.cfg.Tracker)
		a.applyAckermann(a.throttle, a.turn)
		a.setSonarAngle(90)
	case car.ModeAuto:
		a.controlAuto(now)
	case car.ModeLink:
		if now.Sub(a.lastLink) > a.cfg.LinkTimeout {
			a.mode = car.ModeManual
			a.ready = false
			a.stop()
			return
		}
		a.throttle, a.turn = car.LinkOutput(a.linkThrottle, a.linkTurn)
		a.applyAckermann(a.throttle, a.turn)
		a.setSonarAngle(90)
	default:
		a.mode = car.ModeManual
		a.ready = false
		a.stop()
	}
}

func (a *app) controlAuto(now time.Time) {
	irL, irR := a.irState()
	out := a.avoider.Update(car.AvoidInput{
		NowMs:        int64(now.Sub(a.start) / time.Millisecond),
		DistanceMM:   a.dist,
		SampleSeq:    a.distSeq,
		IRLeft:       irL,
		IRRight:      irR,
		YawCentiDeg:  a.yawCenti,
		HasIMU:       a.mpu != nil,
		BaseThrottle: a.level,
	})
	a.setSonarAngle(out.SonarAngle)

	if out.State == car.AvoidTurn && a.cfg.Avoid.TurnMode == car.TurnTank {
		a.doTankTurn(out.TurnLeft)
		a.throttle = 0
		a.turn = 0
		return
	}

	a.throttle = out.Throttle
	a.turn = out.Turn
	a.applyAckermann(a.throttle, a.turn)
}

func (a *app) applyAckermann(throttle, turn int16) {
	a.setServoPulse(a.cfg.TurnChannel, car.ServoTurnPulse(turn, a.cfg.TurnServo))
	left, right := car.AckermannMix(throttle, turn)
	a.driver.SetSpeed(left, right)
}

func (a *app) stop() {
	a.driver.SetSpeed(0, 0)
	a.setServoPulse(a.cfg.TurnChannel, car.ServoTurnPulse(0, a.cfg.TurnServo))
}

func (a *app) doTankTurn(left bool) {
	speed := a.cfg.Avoid.TankSpeed
	if left {
		a.setServoPulse(a.cfg.TurnChannel, car.ServoTurnPulse(-100, a.cfg.TurnServo))
		a.driver.SetSpeed(-speed, speed)
		return
	}
	a.setServoPulse(a.cfg.TurnChannel, car.ServoTurnPulse(100, a.cfg.TurnServo))
	a.driver.SetSpeed(speed, -speed)
}

func (a *app) irState() (left, right bool) {
	mask := a.hub.SensorMask()
	return mask&(uint32(1)<<bitIRLeft) != 0,
		mask&(uint32(1)<<bitIRRight) != 0
}

func (a *app) setSonarPulse(pulse int) {
	if pulse == a.lastSonarPulse {
		return
	}
	a.lastSonarPulse = pulse
	a.setServoPulse(a.cfg.UltrasonicChannel, pulse)
}

func (a *app) setSonarAngle(angle int) {
	a.setSonarPulse(car.ServoAnglePulse(angle, a.cfg.Servo))
}

func (a *app) sendTelemetry() {
	a.telemetrySeq++
	a.speedL = int16(a.encL.Get())
	a.speedR = int16(a.encR.Get())

	t := a.currentTelemetry()
	p := protocol.NewTelemetryPacket(a.telemetrySeq, t)
	var buf [protocol.MaxFrameLen]byte
	if n := p.Encode(buf[:]); n > 0 {
		uart.Write(buf[:n])
	}
}

func (a *app) currentTelemetry() protocol.Telemetry {
	flags := uint8(0)
	if a.ready {
		flags |= protocol.FlagReady
	}
	if a.conn {
		flags |= protocol.FlagPS2
	}
	if a.mode == car.ModeLink {
		flags |= protocol.FlagLink
	}
	if a.mode == car.ModeAuto && a.avoider.State() != car.AvoidIdle {
		flags |= protocol.FlagAvoiding
	}
	irL, irR := a.irState()
	if irL || irR || (a.dist >= 0 && a.dist < a.cfg.Avoid.ThresholdMM) {
		flags |= protocol.FlagObstacle
	}
	if a.mpu != nil {
		flags |= protocol.FlagIMU
	}
	trackerMask := a.tracker.GetMask()
	if trackerMask != 0 {
		flags |= protocol.FlagLineActive
	}

	dist := uint16(protocol.InvalidDistance)
	if a.dist >= 0 && a.dist <= 65534 {
		dist = uint16(a.dist)
	}

	return protocol.Telemetry{
		Mode:        uint8(a.mode),
		Flags:       flags,
		Throttle:    int8(a.throttle),
		Turn:        int8(a.turn),
		DistanceMM:  dist,
		IRMask:      uint16(a.hub.SensorMask()),
		TrackerMask: trackerMask,
		YawCentiDeg: int16(a.yawCenti),
		SpeedL:      a.speedL,
		SpeedR:      a.speedR,
	}
}

func (a *app) draw() {
	a.oled.Clear()
	a.oled.ShowLine(0, "AkeMan M:"+tool.Itoa(int(a.mode)))
	a.oled.ShowLine(1, "Conn:"+tool.BoolStr(a.conn)+" Rdy:"+tool.BoolStr(a.ready))
	irL, irR := a.irState()
	a.oled.ShowLine(2, "Dist:"+tool.Itoa(int(a.dist))+" OL:"+tool.BoolStr(irL)+" OR:"+tool.BoolStr(irR))
	a.oled.ShowLine(3, "Thr:"+tool.Itoa(int(a.throttle))+" Turn:"+tool.Itoa(int(a.turn)))
	a.oled.ShowLine(4, "Yaw:"+tool.Itoa(int(a.yawCenti))+" Lvl:"+tool.Itoa(int(a.level)))
	a.oled.ShowLine(5, "Err:"+tool.Itoa(int(a.trkErr))+" Avo:"+tool.Itoa(int(a.avoider.State())))
	a.oled.ShowLine(6, "T:"+a.tracker.GetPinState())
	a.oled.ShowLine(7, "Spd L:"+tool.Itoa(int(a.speedL))+" R:"+tool.Itoa(int(a.speedR)))
	a.oled.Display()
}

func (a *app) uartReceiver() {
	parser := protocol.NewParser()
	for {
		if uart.Buffered() > 0 {
			b, err := uart.ReadByte()
			if err != nil {
				time.Sleep(time.Millisecond)
				continue
			}
			if p, ok := parser.Feed(b); ok {
				select {
				case a.uartCmd <- p:
				default:
				}
			}
		} else {
			time.Sleep(time.Millisecond)
		}
	}
}

func (a *app) handleUART(now time.Time) {
	for {
		select {
		case p := <-a.uartCmd:
			a.execute(p, now)
		default:
			return
		}
	}
}

func (a *app) execute(p protocol.Packet, now time.Time) {
	switch p.Dev {
	case protocol.DevSystem:
		switch p.Cmd {
		case protocol.CmdSystemStop:
			a.ready = false
			a.throttle = 0
			a.turn = 0
		case protocol.CmdSystemPing:
		case protocol.CmdSystemStatus:
			t := a.currentTelemetry()
			pl := t.Payload()
			a.sendResponse(p, protocol.ResultOK, pl[:])
			return
		case protocol.CmdSystemSetMode:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			switch car.Mode(p.Payload[0]) {
			case car.ModeManual:
				a.mode = car.ModeManual
				a.avoider.Reset()
			case car.ModeTracker:
				a.mode = car.ModeTracker
				a.trackerPID.Reset()
				a.avoider.Reset()
			case car.ModeAuto:
				a.mode = car.ModeAuto
				a.avoider.Reset()
			case car.ModeLink:
				a.mode = car.ModeLink
				a.ready = true
				a.lastLink = now
				a.linkThrottle = 0
				a.linkTurn = 0
			default:
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
		case protocol.CmdSystemSetTelemetry:
		case protocol.CmdSystemSetReady:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.ready = p.Payload[0] != 0
		case protocol.CmdSystemReset:
			a.ready = false
			a.mode = car.ModeManual
			a.throttle = 0
			a.turn = 0
			a.linkThrottle = 0
			a.linkTurn = 0
			a.avoider.Reset()
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevChassis:
		switch p.Cmd {
		case protocol.CmdChassisStop:
			a.ready = false
			a.throttle = 0
			a.turn = 0
		case protocol.CmdChassisSetDrive:
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			if a.mode != car.ModeLink {
				a.sendResponse(p, protocol.ResultNotReady, nil)
				return
			}
			a.linkThrottle = int16(int8(p.Payload[0]))
			a.linkTurn = int16(int8(p.Payload[1]))
			a.lastLink = now
		case protocol.CmdChassisSetWheel:
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			if a.mode != car.ModeLink {
				a.sendResponse(p, protocol.ResultNotReady, nil)
				return
			}
			left := int16(int8(p.Payload[0]))
			right := int16(int8(p.Payload[1]))
			a.linkThrottle, a.linkTurn = car.WheelToArcade(left, right)
			a.lastLink = now
		case protocol.CmdChassisSetPID:
			if p.Len < 6 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.trackerPID.Kp = int32(int16(binary.BigEndian.Uint16(p.Payload[0:2])))
			a.trackerPID.Ki = int32(int16(binary.BigEndian.Uint16(p.Payload[2:4])))
			a.trackerPID.Kd = int32(int16(binary.BigEndian.Uint16(p.Payload[4:6])))
		case protocol.CmdChassisSetLevel:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			lvl := int16(p.Payload[0])
			if lvl < 0 {
				lvl = 0
			}
			if lvl > a.cfg.MaxLevel {
				lvl = a.cfg.MaxLevel
			}
			a.level = lvl
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevSteering:
		switch p.Cmd {
		case protocol.CmdSteeringSetAngle:
			if p.Len < 2 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setServoAngle(p.Payload[0], int(p.Payload[1]))
		case protocol.CmdSteeringSetPulse:
			if p.Len < 3 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			pulseUs := int(binary.BigEndian.Uint16(p.Payload[1:3]))
			a.setServoPulse(p.Payload[0], pulseUs*1000)
		case protocol.CmdSteeringCenter:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setServoAngle(p.Payload[0], 90)
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevSonar:
		switch p.Cmd {
		case protocol.CmdSonarRead:
			var pl [2]byte
			d := uint16(protocol.InvalidDistance)
			if a.dist >= 0 && a.dist <= 65534 {
				d = uint16(a.dist)
			}
			binary.BigEndian.PutUint16(pl[:], d)
			a.sendResponse(p, protocol.ResultOK, pl[:])
			return
		case protocol.CmdSonarSetServoAngle:
			if p.Len < 1 {
				a.sendResponse(p, protocol.ResultBadArg, nil)
				return
			}
			a.setServoAngle(a.cfg.UltrasonicChannel, int(p.Payload[0]))
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	case protocol.DevTracker:
		if p.Cmd != protocol.CmdTrackerRead {
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}
		var pl [4]byte
		binary.BigEndian.PutUint16(pl[0:2], uint16(int16(a.trkErr)))
		binary.BigEndian.PutUint16(pl[2:4], a.tracker.GetMask())
		a.sendResponse(p, protocol.ResultOK, pl[:])
		return

	case protocol.DevIMU:
		if a.mpu == nil {
			a.sendResponse(p, protocol.ResultNotReady, nil)
			return
		}
		switch p.Cmd {
		case protocol.CmdIMUReadYaw:
			var pl [4]byte
			binary.BigEndian.PutUint32(pl[:], uint32(a.yawCenti))
			a.sendResponse(p, protocol.ResultOK, pl[:])
			return
		case protocol.CmdIMUResetYaw:
			a.mpu.ResetYaw()
			a.yawCenti = 0
		default:
			a.sendResponse(p, protocol.ResultBadCmd, nil)
			return
		}

	default:
		a.sendResponse(p, protocol.ResultBadCmd, nil)
		return
	}

	a.sendResponse(p, protocol.ResultOK, nil)
}

func (a *app) sendResponse(req protocol.Packet, result uint8, payload []byte) {
	var data [protocol.MaxPayload]byte
	data[0] = result
	n := 1
	if len(payload) > 0 {
		n += copy(data[1:], payload)
	}
	resp := protocol.NewPacket(protocol.TypeRsp, req.Dev, req.Cmd, req.Seq, data[:n])
	var buf [protocol.MaxFrameLen]byte
	if size := resp.Encode(buf[:]); size > 0 {
		uart.Write(buf[:size])
	}
}

func (a *app) setServoPulse(ch uint8, pulseNs int) {
	a.servos.SetPhased(ch, 0, car.PulseToTick(pulseNs, a.cfg.Servo))
}

func (a *app) setServoAngle(ch uint8, angle int) {
	cfg := a.cfg.Servo
	if ch == a.cfg.TurnChannel {
		cfg = a.cfg.TurnServo
	}
	a.setServoPulse(ch, car.ServoAnglePulse(angle, cfg))
}
```

- [ ] **Step 3: 删除旧入口与备份**

```bash
git rm app/stm32/akeman/car.go app/stm32/akeman/car.go.bak app/stm32/akeman/car.go.bak2
```

- [ ] **Step 4: 格式化、测试、编译并记录尺寸**

Run:

```bash
gofmt -w app/stm32/akeman/main.go app/stm32/akeman/config.go
go test ./pkg/car ./pkg/protocol ./pkg/tool
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
```

Expected: 测试 PASS；编译成功。若 Flash 超过 63,000 字节，先执行设计规格第 11 节的降级顺序，并在 `docs/verification.md` 记录每次变化。

- [ ] **Step 5: 提交**

```bash
git add app/stm32/akeman/main.go app/stm32/akeman/config.go docs/verification.md
git commit -m "refactor(akeman): rewrite entry with scheduler, MPU and arc avoidance"
```

---

## Task 11: 上位机串口客户端与新 CLI

**Files:**
- Create: `host/link/link.go`
- Rewrite: `host/ioctrl/cmd.go`

**Interfaces:**
- Consumes: `pkg/protocol`、`go.bug.st/serial`。
- Produces:
  - `link.Open(port string, baud int) (*link.Client, error)`
  - `(*Client).Send(protocol.Packet) error`
  - `(*Client).ReadOne(timeout time.Duration) (protocol.Packet, error)`
  - `(*Client).ReadResponse(seq uint8, timeout time.Duration) (protocol.Packet, error)`
  - `link.ErrTimeout`
  - CLI 子命令：`ping/status/stop/mode/ready/level/drive/wheel/pid/servo/pulse/center/sonar/tracker/yaw/reset-yaw/monitor`

- [ ] **Step 1: 写 `host/link/link.go`**

```go
package link

import (
	"errors"
	"time"

	"github.com/zombie-k/tinygo/pkg/protocol"
	"go.bug.st/serial"
)

// ErrTimeout 表示在给定时间内没有收到数据包。
var ErrTimeout = errors.New("timeout")

type Client struct {
	port   serial.Port
	parser *protocol.Parser
}

func Open(portName string, baud int) (*Client, error) {
	port, err := serial.Open(portName, &serial.Mode{
		BaudRate: baud,
		DataBits: 8,
		Parity:   serial.NoParity,
		StopBits: serial.OneStopBit,
	})
	if err != nil {
		return nil, err
	}
	if err := port.SetReadTimeout(50 * time.Millisecond); err != nil {
		port.Close()
		return nil, err
	}
	return &Client{port: port, parser: protocol.NewParser()}, nil
}

func (c *Client) Close() error {
	return c.port.Close()
}

func (c *Client) Send(p protocol.Packet) error {
	var buf [protocol.MaxFrameLen]byte
	n := p.Encode(buf[:])
	if n == 0 {
		return errors.New("protocol encode failed")
	}
	_, err := c.port.Write(buf[:n])
	return err
}

// ReadOne 读取并返回任意一个完整数据包。
func (c *Client) ReadOne(timeout time.Duration) (protocol.Packet, error) {
	deadline := time.Now().Add(timeout)
	buf := make([]byte, 64)
	for time.Now().Before(deadline) {
		n, err := c.port.Read(buf)
		if err != nil {
			return protocol.Packet{}, err
		}
		for i := 0; i < n; i++ {
			if p, ok := c.parser.Feed(buf[i]); ok {
				return p, nil
			}
		}
	}
	return protocol.Packet{}, ErrTimeout
}

// ReadResponse 读取直到收到匹配 seq 的响应帧。
func (c *Client) ReadResponse(seq uint8, timeout time.Duration) (protocol.Packet, error) {
	deadline := time.Now().Add(timeout)
	for time.Now().Before(deadline) {
		p, err := c.ReadOne(time.Until(deadline))
		if err != nil {
			return protocol.Packet{}, err
		}
		if p.Type == protocol.TypeRsp && p.Seq == seq {
			return p, nil
		}
	}
	return protocol.Packet{}, ErrTimeout
}
```

- [ ] **Step 2: 重写 `host/ioctrl/cmd.go`**

```go
package main

import (
	"encoding/binary"
	"errors"
	"flag"
	"fmt"
	"log"
	"os"
	"strconv"
	"time"

	"github.com/zombie-k/tinygo/host/link"
	"github.com/zombie-k/tinygo/pkg/protocol"
)

func main() {
	port := flag.String("p", "/dev/rfcomm0", "serial port")
	baud := flag.Int("b", 115200, "baud rate")
	flag.Parse()

	args := flag.Args()
	if len(args) == 0 {
		usage()
		os.Exit(2)
	}

	c, err := link.Open(*port, *baud)
	if err != nil {
		log.Fatalf("打开串口失败: %v", err)
	}
	defer c.Close()

	if args[0] == "monitor" {
		log.Printf("monitor %s @ %d", *port, *baud)
		for {
			p, err := c.ReadOne(2 * time.Second)
			if err != nil {
				if errors.Is(err, link.ErrTimeout) {
					continue
				}
				log.Fatalf("读取失败: %v", err)
			}
			printPacket(p)
		}
	}

	pkt, err := build(args)
	if err != nil {
		log.Fatalf("参数错误: %v", err)
	}
	if err := c.Send(pkt); err != nil {
		log.Fatalf("发送失败: %v", err)
	}
	resp, err := c.ReadResponse(pkt.Seq, 2*time.Second)
	if err != nil {
		log.Fatalf("等待响应失败: %v", err)
	}
	printPacket(resp)
}

func usage() {
	fmt.Fprintln(os.Stderr, `用法:
  host/ioctrl [-p PORT] [-b BAUD] <命令> [参数...]

命令:
  ping
  status
  stop
  mode <0=manual 1=tracker 2=auto 3=link>
  ready <0|1>
  level <0..100>
  drive <throttle -100..100> <turn -100..100>
  wheel <left -100..100> <right -100..100>
  pid <kp> <ki> <kd>
  servo <channel> <angle 0..180>
  pulse <channel> <pulse_us 500..2500>
  center <channel>
  sonar
  tracker
  yaw
  reset-yaw
  monitor`)
}

func build(args []string) (protocol.Packet, error) {
	seq := uint8(time.Now().UnixNano())
	cmd := args[0]

	switch cmd {
	case "ping":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemPing, seq, nil), nil
	case "status":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemStatus, seq, nil), nil
	case "stop":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemStop, seq, nil), nil
	case "mode":
		v, err := argInt(args, 1, 0, 3)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetMode, seq, []byte{byte(v)}), nil
	case "ready":
		v, err := argInt(args, 1, 0, 1)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSystem, protocol.CmdSystemSetReady, seq, []byte{byte(v)}), nil
	case "level":
		v, err := argInt(args, 1, 0, 100)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetLevel, seq, []byte{byte(v)}), nil
	case "drive":
		th, err := argInt(args, 1, -100, 100)
		if err != nil {
			return protocol.Packet{}, err
		}
		tu, err := argInt(args, 2, -100, 100)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetDrive, seq,
			[]byte{byte(int8(th)), byte(int8(tu))}), nil
	case "wheel":
		l, err := argInt(args, 1, -100, 100)
		if err != nil {
			return protocol.Packet{}, err
		}
		r, err := argInt(args, 2, -100, 100)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetWheel, seq,
			[]byte{byte(int8(l)), byte(int8(r))}), nil
	case "pid":
		kp, err := argInt(args, 1, -32768, 32767)
		if err != nil {
			return protocol.Packet{}, err
		}
		ki, err := argInt(args, 2, -32768, 32767)
		if err != nil {
			return protocol.Packet{}, err
		}
		kd, err := argInt(args, 3, -32768, 32767)
		if err != nil {
			return protocol.Packet{}, err
		}
		var pl [6]byte
		binary.BigEndian.PutUint16(pl[0:2], uint16(int16(kp)))
		binary.BigEndian.PutUint16(pl[2:4], uint16(int16(ki)))
		binary.BigEndian.PutUint16(pl[4:6], uint16(int16(kd)))
		return protocol.NewPacket(protocol.TypeReq, protocol.DevChassis, protocol.CmdChassisSetPID, seq, pl[:]), nil
	case "servo":
		ch, err := argInt(args, 1, 0, 15)
		if err != nil {
			return protocol.Packet{}, err
		}
		angle, err := argInt(args, 2, 0, 180)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSteering, protocol.CmdSteeringSetAngle, seq,
			[]byte{byte(ch), byte(angle)}), nil
	case "pulse":
		ch, err := argInt(args, 1, 0, 15)
		if err != nil {
			return protocol.Packet{}, err
		}
		us, err := argInt(args, 2, 500, 2500)
		if err != nil {
			return protocol.Packet{}, err
		}
		var pl [3]byte
		pl[0] = byte(ch)
		binary.BigEndian.PutUint16(pl[1:3], uint16(us))
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSteering, protocol.CmdSteeringSetPulse, seq, pl[:]), nil
	case "center":
		ch, err := argInt(args, 1, 0, 15)
		if err != nil {
			return protocol.Packet{}, err
		}
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSteering, protocol.CmdSteeringCenter, seq, []byte{byte(ch)}), nil
	case "sonar":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevSonar, protocol.CmdSonarRead, seq, nil), nil
	case "tracker":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevTracker, protocol.CmdTrackerRead, seq, nil), nil
	case "yaw":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevIMU, protocol.CmdIMUReadYaw, seq, nil), nil
	case "reset-yaw":
		return protocol.NewPacket(protocol.TypeReq, protocol.DevIMU, protocol.CmdIMUResetYaw, seq, nil), nil
	default:
		return protocol.Packet{}, fmt.Errorf("未知命令 %q", cmd)
	}
}

func argInt(args []string, idx, min, max int) (int, error) {
	if len(args) <= idx {
		return 0, fmt.Errorf("缺少第 %d 个参数", idx)
	}
	v, err := strconv.Atoi(args[idx])
	if err != nil {
		return 0, fmt.Errorf("参数 %q 不是整数", args[idx])
	}
	if v < min || v > max {
		return 0, fmt.Errorf("参数 %d 超出范围 %d..%d", v, min, max)
	}
	return v, nil
}

func printPacket(p protocol.Packet) {
	switch p.Type {
	case protocol.TypeRsp:
		if p.Len < 1 {
			fmt.Println("空响应")
			return
		}
		fmt.Printf("RSP dev=0x%02X cmd=0x%02X seq=%d result=%d\n",
			p.Dev, p.Cmd, p.Seq, p.Payload[0])
		if p.Payload[0] != protocol.ResultOK {
			return
		}
		if p.Dev == protocol.DevSystem && p.Cmd == protocol.CmdSystemStatus && p.Len >= 17 {
			printTelemetry(p.Payload[1:17])
			return
		}
		if p.Len > 1 {
			fmt.Printf("payload: % X\n", p.Payload[:p.Len])
		}
	case protocol.TypeEvt:
		if p.Dev == protocol.DevSystem && p.Cmd == protocol.EvtTelemetry && p.Len >= 16 {
			printTelemetry(p.Payload[:16])
			return
		}
		fmt.Printf("EVT dev=0x%02X cmd=0x%02X seq=%d payload=% X\n",
			p.Dev, p.Cmd, p.Seq, p.Payload[:p.Len])
	default:
		fmt.Printf("TYPE=0x%02X dev=0x%02X cmd=0x%02X seq=%d payload=% X\n",
			p.Type, p.Dev, p.Cmd, p.Seq, p.Payload[:p.Len])
	}
}

func printTelemetry(b []byte) {
	var p protocol.Packet
	p.Len = 16
	copy(p.Payload[:], b)
	t, ok := protocol.ParseTelemetry(p)
	if !ok {
		fmt.Printf("telemetry payload: % X\n", b)
		return
	}
	fmt.Printf("mode=%d flags=0x%02X thr=%d turn=%d dist=%dmm ir=0x%04X track=0x%04X yaw=%d L=%d R=%d\n",
		t.Mode, t.Flags, t.Throttle, t.Turn, t.DistanceMM,
		t.IRMask, t.TrackerMask, t.YawCentiDeg, t.SpeedL, t.SpeedR)
}
```

- [ ] **Step 3: 格式化并验证 host 编译**

Run:

```bash
gofmt -w host/link/link.go host/ioctrl/cmd.go
go build ./host/link ./host/ioctrl
go test ./pkg/protocol
```

Expected: 编译与测试通过。

- [ ] **Step 4: 在文档中标记遗留 host 工具**

在 `docs/analysis.md`（Task 13 创建）与 `docs/implementation.md`（Task 14 创建）中写：

- `host/pi4b`、`host/gamepad` 仍使用旧的 `pkg/ioctrl` 帧，已不兼容新固件；保留为历史参考，新的串口控制请使用 `host/ioctrl`。
- 若后续需要恢复 Pi4B/手柄上位机，按 `host/link` + `pkg/protocol` 重写。

（本步骤只记录，不修改这两个遗留程序。）

- [ ] **Step 5: 提交**

```bash
git add host/link/link.go host/ioctrl/cmd.go
git commit -m "feat(host): add protocol link client and rewrite ioctrl CLI"
```

---

## Task 12: 上位机 GUI 与模拟器改用新协议

**Files:**
- Create: `host/gui/protocol.py`
- Modify: `host/gui/ui.py`
- Modify: `host/gui/pid.py`
- Modify: `host/gui/simulator.py`

**Interfaces:**
- Consumes: `pkg/protocol` 的帧格式与遥测定义。
- Produces: Python 侧 `encode_request`、`Parser`、`decode_telemetry`、设备/命令常量。

- [ ] **Step 1: 写 `host/gui/protocol.py`**

```python
import struct

SYNC = b"\xAA\x55"
VER = 0x01
TAIL = 0xED
MAX_PAYLOAD = 32
FRAME_OVERHEAD = 10
MAX_FRAME = FRAME_OVERHEAD + MAX_PAYLOAD

TYPE_REQ = 0x01
TYPE_RSP = 0x02
TYPE_EVT = 0x03

DEV_SYSTEM = 0x00
DEV_CHASSIS = 0x01
DEV_STEERING = 0x02
DEV_SONAR = 0x03
DEV_TRACKER = 0x04
DEV_IMU = 0x05

CMD_SYSTEM_STOP = 0x00
CMD_SYSTEM_PING = 0x01
CMD_SYSTEM_STATUS = 0x02
CMD_SYSTEM_SET_MODE = 0x10
CMD_SYSTEM_SET_TELEMETRY = 0x11
CMD_SYSTEM_SET_READY = 0x12
CMD_SYSTEM_RESET = 0xFF

CMD_CHASSIS_STOP = 0x00
CMD_CHASSIS_SET_DRIVE = 0x01
CMD_CHASSIS_SET_WHEEL = 0x02
CMD_CHASSIS_SET_PID = 0x03
CMD_CHASSIS_SET_LEVEL = 0x04

CMD_STEERING_SET_ANGLE = 0x01
CMD_STEERING_SET_PULSE = 0x02
CMD_STEERING_CENTER = 0x03

CMD_SONAR_READ = 0x01
CMD_SONAR_SET_SERVO_ANGLE = 0x02

CMD_TRACKER_READ = 0x01

CMD_IMU_READ_YAW = 0x01
CMD_IMU_RESET_YAW = 0x02

EVT_TELEMETRY = 0x20
EVT_OBSTACLE = 0x21
EVT_MODE_CHANGED = 0x22
EVT_ERROR = 0x23

FLAG_READY = 1 << 0
FLAG_PS2 = 1 << 1
FLAG_AVOIDING = 1 << 2
FLAG_OBSTACLE = 1 << 3
FLAG_IMU = 1 << 4
FLAG_LINE_ACTIVE = 1 << 5
FLAG_LINK = 1 << 6
FLAG_ERROR = 1 << 7

RESULT_OK = 0
RESULT_BAD_FRAME = 1
RESULT_BAD_CMD = 2
RESULT_BAD_ARG = 3
RESULT_BUSY = 4
RESULT_NOT_READY = 5


def crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def encode_request(dev: int, cmd: int, seq: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too large")
    body = bytes([VER, TYPE_REQ, dev, cmd, seq & 0xFF, len(payload)]) + payload
    return SYNC + body + bytes([crc8(body), TAIL])


def encode_telemetry_payload(mode, flags, throttle, turn, dist, ir, tracker, yaw, speed_l, speed_r):
    return struct.pack(">BBbbHHHhhh", mode, flags, throttle, turn, dist, ir, tracker, yaw, speed_l, speed_r)


def decode_telemetry(payload: bytes):
    if len(payload) < 16:
        return None
    mode, flags, throttle, turn, dist, ir, tracker, yaw, speed_l, speed_r = struct.unpack(
        ">BBbbHHHhhh", payload[:16]
    )
    return {
        "mode": mode,
        "flags": flags,
        "throttle": throttle,
        "turn": turn,
        "distance": dist,
        "ir": ir,
        "tracker": tracker,
        "yaw": yaw,
        "speed_l": speed_l,
        "speed_r": speed_r,
    }


class Parser:
    def __init__(self):
        self.buf = bytearray()

    def feed(self, data: bytes):
        self.buf.extend(data)
        packets = []
        while True:
            start = self.buf.find(SYNC)
            if start < 0:
                if len(self.buf) > 1:
                    del self.buf[:-1]
                break
            if start > 0:
                del self.buf[:start]
            if len(self.buf) < 8:
                break
            ln = self.buf[7]
            total = FRAME_OVERHEAD + ln
            if ln > MAX_PAYLOAD:
                del self.buf[0]
                continue
            if len(self.buf) < total:
                break
            frame = bytes(self.buf[:total])
            if frame[-1] != TAIL or crc8(frame[2:8 + ln]) != frame[8 + ln]:
                del self.buf[0]
                continue
            packets.append(
                {
                    "type": frame[3],
                    "dev": frame[4],
                    "cmd": frame[5],
                    "seq": frame[6],
                    "payload": frame[8:8 + ln],
                }
            )
            del self.buf[:total]
        return packets
```

- [ ] **Step 2: 修改 `host/gui/ui.py` 的协议层**

1. 删除旧的 `HEADER`、`TAIL`、`PACKET_LEN` 与设备/命令常量，改为：

```python
from protocol import (
    Parser, encode_request, decode_telemetry, crc8,
    DEV_SYSTEM, DEV_CHASSIS, DEV_STEERING,
    CMD_SYSTEM_STATUS, CMD_CHASSIS_SET_WHEEL, CMD_CHASSIS_SET_PID,
    CMD_CHASSIS_STOP, CMD_STEERING_SET_ANGLE,
    TYPE_EVT, EVT_TELEMETRY,
)
```

2. 在 `__init__` 中增加：

```python
self.parser = Parser()
self.seq = 0
```

3. 用以下实现替换 `send_packet`：

```python
def send_packet(self, dev_type, cmd, payload=b""):
    if not self.is_connected or not self.ser:
        return
    self.seq = (self.seq + 1) & 0xFF
    try:
        self.ser.write(encode_request(dev_type, cmd, self.seq, payload))
    except Exception:
        self.is_connected = False
        self.btn_connect.config(text="Connect")
```

4. 用以下实现替换 `send_pid`：

```python
def send_pid(self):
    kp = int(self.vars_pid['Kp'].get())
    ki = int(self.vars_pid['Ki'].get())
    kd = int(self.vars_pid['Kd'].get())
    payload = struct.pack('>hhh', kp, ki, kd)
    self.send_packet(DEV_CHASSIS, CMD_CHASSIS_SET_PID, payload)
    print(f"Sent PID: P={kp} I={ki} D={kd}")
```

5. 用以下实现替换 `on_speed_change` 的速度下发部分：

```python
def on_speed_change(self, val):
    speed = int(float(val))
    self.target_speed = speed
    if self.lbl_speed is not None:
        self.lbl_speed.config(text=f"Speed: {speed}%")
    self.send_packet(DEV_CHASSIS, CMD_CHASSIS_SET_WHEEL,
                     struct.pack('>bb', speed, speed))
```

6. 用以下实现替换 `emergency_stop`：

```python
def emergency_stop(self):
    self.scale_speed.set(0)
    self.target_speed = 0
    if self.lbl_speed is not None:
        self.lbl_speed.config(text="Speed: 0%")
    self.send_packet(DEV_CHASSIS, CMD_CHASSIS_STOP)
```

7. 用以下实现替换 `move_servo` 的发送部分：

```python
payload = struct.pack('>BB', 0, self.servo_h_angle)
self.send_packet(DEV_STEERING, CMD_STEERING_SET_ANGLE, payload)
```

8. 用以下实现替换 `read_loop`：

```python
def read_loop(self):
    while self.is_connected:
        try:
            if self.ser.in_waiting:
                for pkt in self.parser.feed(self.ser.read(self.ser.in_waiting)):
                    if pkt["type"] == TYPE_EVT and pkt["cmd"] == EVT_TELEMETRY:
                        self.parse_telemetry(pkt)
            else:
                time.sleep(0.01)
        except Exception as e:
            print(f"Read error: {e}")
            self.is_connected = False
            break
```

9. 用以下实现替换 `parse_telemetry`：

```python
def parse_telemetry(self, pkt):
    t = decode_telemetry(pkt["payload"])
    if t is None:
        return
    ir_left = (t["ir"] & 1) != 0
    ir_right = (t["ir"] & 2) != 0
    self.root.after(0, self.update_ui_labels,
                    t["distance"], t["speed_l"], t["speed_r"], ir_left, ir_right)
    self.data_l.append(t["speed_l"])
    self.data_r.append(t["speed_r"])
    self.data_target.append(abs(self.target_speed) * 0.6)
```

10. 将 PID 默认值与滑块范围改为与固件一致：

```python
for key, default in [('Kp', 300), ('Ki', 0), ('Kd', 800)]:
    ...
    s = ttk.Scale(f, from_=0, to=1000, variable=var, orient=tk.HORIZONTAL, length=120)
```

`send_pid` 直接发送整数系数（不再乘 1000），因为固件 `pid.New(300, 0, 800)` 使用的是原始系数。

- [ ] **Step 3: 对 `host/gui/pid.py` 做同样的协议层修改**

`pid.py` 的具体改动：

1. 删除旧的 `HEADER`、`TAIL`、`PACKET_LEN` 与 `CMD_*` 常量，改为：

```python
from protocol import (
    Parser, encode_request, decode_telemetry,
    DEV_SYSTEM, DEV_CHASSIS,
    CMD_SYSTEM_RESET, CMD_CHASSIS_SET_WHEEL, CMD_CHASSIS_SET_PID,
    CMD_CHASSIS_STOP, TYPE_EVT, EVT_TELEMETRY,
)
```

2. `__init__` 增加 `self.parser = Parser()`、`self.seq = 0`。

3. `send_packet(cmd, payload)` 改为：

```python
def send_packet(self, cmd, payload=b""):
    if not self.is_connected or not self.ser:
        return
    self.seq = (self.seq + 1) & 0xFF
    try:
        self.ser.write(encode_request(DEV_CHASSIS, cmd, self.seq, payload))
    except Exception:
        self.is_connected = False
        self.btn_connect.config(text="Connect")
```

4. `send_pid` 改为：

```python
def send_pid(self):
    kp = int(self.vars_pid['Kp'].get())
    ki = int(self.vars_pid['Ki'].get())
    kd = int(self.vars_pid['Kd'].get())
    self.send_packet(CMD_CHASSIS_SET_PID, struct.pack('>hhh', kp, ki, kd))
    print(f"Sent PID: P={kp} I={ki} D={kd}")
```

5. `on_speed_change` 改为：

```python
def on_speed_change(self, val):
    speed = int(float(val))
    self.target_speed = speed
    self.lbl_speed.config(text=f"Speed: {speed}%")
    self.send_packet(CMD_CHASSIS_SET_WHEEL, struct.pack('>bb', speed, speed))
```

6. `emergency_stop` 改为 `self.send_packet(CMD_CHASSIS_STOP)`；`emergency_reset` 改为：

```python
def emergency_reset(self):
    self.scale_speed.set(0)
    self.target_speed = 0
    self.lbl_speed.config(text="Speed: 0%")
    self.send_packet(CMD_SYSTEM_RESET)
```

但在 `pid.py` 中 `send_packet` 默认发 `DEV_CHASSIS`，复位命令需要单独发：

```python
def send_system(self, cmd, payload=b""):
    if not self.is_connected or not self.ser:
        return
    self.seq = (self.seq + 1) & 0xFF
    self.ser.write(encode_request(DEV_SYSTEM, cmd, self.seq, payload))
```

`emergency_reset` 调用 `self.send_system(CMD_SYSTEM_RESET)`。

7. `read_loop` 改为：

```python
def read_loop(self):
    while self.is_connected:
        try:
            if self.ser.in_waiting:
                for pkt in self.parser.feed(self.ser.read(self.ser.in_waiting)):
                    if pkt["type"] == TYPE_EVT and pkt["cmd"] == EVT_TELEMETRY:
                        self.parse_telemetry(pkt)
            else:
                time.sleep(0.01)
        except Exception as e:
            print(f"Read error: {e}")
            self.is_connected = False
            break
```

8. `parse_telemetry` 改为：

```python
def parse_telemetry(self, pkt):
    t = decode_telemetry(pkt["payload"])
    if t is None:
        return
    ir_left = (t["ir"] & 1) != 0
    ir_right = (t["ir"] & 2) != 0
    self.root.after(0, self.update_ui_labels,
                    t["distance"], t["speed_l"], t["speed_r"], ir_left, ir_right)
    self.data_l.append(t["speed_l"])
    self.data_r.append(t["speed_r"])
    self.data_target.append(abs(self.target_speed) * 0.6)
```

9. 将 PID 默认值改为 `300/0/800`，滑块范围改为 `0..1000`，与 `ui.py` 一致。

- [ ] **Step 4: 修改 `host/gui/simulator.py` 的发送逻辑**

删除自定义 `0xAA 0x55 ... 0xCC` 包，改为：

```python
from protocol import encode_request, DEV_SYSTEM, DEV_CHASSIS, CMD_SYSTEM_SET_MODE, CMD_CHASSIS_SET_DRIVE
```

在 `toggle_serial` 连接成功后发送一次：

```python
self.serial_port.write(encode_request(DEV_SYSTEM, CMD_SYSTEM_SET_MODE, 1, b"\x03"))
```

`serial_tx_loop` 改为：

```python
def serial_tx_loop(self):
    seq = 2
    while True:
        if self.is_connected and self.serial_port:
            throttle = int((128 - self.state['RY']) * 100 / 128)
            turn = int((self.state['LX'] - 128) * 100 / 128)
            try:
                self.serial_port.write(
                    encode_request(DEV_CHASSIS, CMD_CHASSIS_SET_DRIVE, seq,
                                   bytes([throttle & 0xFF, turn & 0xFF]))
                )
                seq = (seq + 1) & 0xFF
            except Exception:
                pass
        time.sleep(0.05)
```

- [ ] **Step 5: 语法检查**

Run:

```bash
python3 -m py_compile host/gui/protocol.py host/gui/ui.py host/gui/pid.py host/gui/simulator.py
```

Expected: 无输出（成功）。

- [ ] **Step 6: 提交**

```bash
git add host/gui/protocol.py host/gui/ui.py host/gui/pid.py host/gui/simulator.py
git commit -m "feat(host-gui): migrate Python tools to v1 protocol"
```

---

## Task 13: 代码分析报告与需求文档

**Files:**
- Create: `docs/analysis.md`
- Create: `docs/requirements.md`

**Interfaces:**
- Consumes: 原 `app/stm32/*/car.go`、共享驱动、git 历史、Task 1 的基线尺寸。
- Produces: 后续文档与重新设计需求的输入；问题到任务的追溯。

- [ ] **Step 1: 写 `docs/analysis.md`**

必须包含以下章节与内容：

1. **系统概述**：两台车的机械结构、执行器、传感器、控制链路；akeman 与 arcade 差异表。
2. **当前架构**：入口文件、直接依赖包、初始化顺序、运行时 Ticker/goroutine 列表；用一张表列出“文件 → 职责 → 是否进入固件构建”。
3. **功能实现映射**：手动、循迹、自动避障、OLED、UART、PS2、超声波、MPU、编码器的现有实现位置与调用链。
4. **问题清单**：按 P0/P1/P2 分级，至少覆盖：
   - akeman 油门 `level` 二次缩放（模式层 + `UpdateCarState`）。
   - 协议三端不一致：固件 22 字节 `0x55 0xAA`、`host/pi4b` 8 字节 `0xAB`、arcade `Uint16` vs akeman `Uint32`。
   - akeman I2C 100kHz + OLED 每 100ms 全屏刷新导致控制环阻塞。
   - PS2 失联后循迹模式继续行驶。
   - 两车 ready 按键语义不一致。
   - 避障不可达状态 `avoidScanTrigger/avoidScanWaitMeas` 与 `isTriggered` 耦合。
   - L298N `uint16(speed)==0xFFFF` 哨兵忽略 `-1`。
   - `tool.Itoa` 不支持负数。
   - `pkg/dwt/dwt.go` 整文件被注释。
   - `pkg/uart/serial.go` 引用不存在的 `protocol` 包。
   - `sensor/display` 与 `pkg/display`、`pkg/playstation` 与 `pkg/remote/playstation` 等重复实现。
   - 根目录 `cmd`/`uart` 二进制、`car.go.bak*`、无 `.gitignore`/README。
   - TB6612FNG 注释与 L298N 实际驱动不符；`ModeConfig`/`bluetooth` 未使用。
5. **重复与死代码清单**：文件、行数、是否可删、是否本次处理。
6. **资源占用**：Task 1 的基线表。
7. **风险**：Flash 余量、I2C 速率、PS2 兼容性、超声回波、MPU 漂移。
8. **重构映射**：每条问题对应 Task 编号与目标行为。

- [ ] **Step 2: 写 `docs/requirements.md`**

必须包含以下编号需求（用表格，每条含 ID、优先级、描述、验收标准）：

**硬件需求 HR**

- HR-001 MCU：STM32F103C8T6，72MHz，64KB Flash / 20KB RAM。
- HR-002 电机：L298N 双路，PWM 频率 100Hz（可配），方向引脚 4 路。
- HR-003 舵机：PCA9685（0x40），20ms 周期；前轮转向 1.166–1.833ms；超声波舵机 0.5–2.5ms。
- HR-004 超声波：HC-SR04，Trig/Echo，DWT 计时。
- HR-005 红外避障：2 路，上拉输入，低有效。
- HR-006 循迹：5 路，上拉输入，低有效。
- HR-007 PS2 手柄：软件 SPI，CLK/SEL/CMD/DAT。
- HR-008 IMU：MPU6050（0x68），仅 akeman；垂直安装用 Y 轴偏航。
- HR-009 显示：SSD1306 128×64（0x3C），8 行调试信息。
- HR-010 通信：UART1 115200 8N1；可选 HC-05 蓝牙透传。
- HR-011 编码器：TIM2/TIM3 硬件正交，仅用于遥测。
- HR-012 供电：5V 电机/舵机、3.3V 逻辑，必须共地。

**功能需求 FR**

- BOOT-001 上电 1s 后启动，LED 闪烁自检，UART 输出启动日志。
- BOOT-002 I2C 初始化前执行总线恢复（9 个时钟脉冲 + STOP）。
- BOOT-003 akeman 上电后静止 2s 完成 MPU 陀螺零偏校准。
- BOOT-004 PS2 握手失败重试 6 次，每次间隔 500ms；失败后 OLED 提示。
- BOOT-005 上电默认 `ready=false`，电机不输出。
- MAN-001 L1 进入手动模式；仅 PS2 连接时响应。
- MAN-002 右摇杆 Y 控制油门，左摇杆 X 控制转向；死区 118–138。
- MAN-003 `level` 0..90，步进 10；三角/叉调整，R1/R2 清零。
- MAN-004 油门 = `stickY × level / 100`；转向 = `stickX × SteeringGainPct / 100`。
- MAN-005 前方红外触发时油门上限 30，倒车不受限。
- MAN-006 `START` 切换 ready，`SELECT` 强制停车。
- TRK-001 L2 进入循迹；切模式时 PID 复位。
- TRK-002 5 路误差权重 200/100/0/-100/-200，全未触发时误差 0。
- TRK-003 转向 = `PID(0, err)/1000`，限幅 `clamp(level×2, 30, 100)`。
- TRK-004 油门 = `level`；level 只缩放一次。
- TRK-005 丢线时误差为 0，车辆按 `level` 直行（保持现状；“丢线停车”列为可选改进，不纳入本次实现）。
- AUTO-001 `Square` 进入自动避障（仅 akeman）。
- AUTO-002 距离 < 350mm 或任一红外触发时进入避障。
- AUTO-003 连续 50ms Ping；扫描角度 左90/左45/右45/右90，舵机等待 300ms。
- AUTO-004 左侧红外触发时左 90/45 距离置 0；右侧同理。
- AUTO-005 四向最大距离 < 350mm 时 180° 调头。
- AUTO-006 45° 与最优 90° 差距 ≤100mm 时优先 45°。
- AUTO-007 默认弧线转向：前轮打角 + 差速 + 偏航闭环；坦克式可配。
- AUTO-008 偏航容差 5°；超时 45°=2.5s、90°=3s、180°=4s。
- AUTO-009 转向完成后 300ms 冷却，再恢复直行。
- AUTO-010 避障期间油门由状态机控制，禁止手动叠加。
- LINK-001 UART `SetMode(3)` 进入 Link，自动 ready。
- LINK-002 Link 下 `SetDrive/SetWheel` 生效；PS2 优先规则见 IF。
- LINK-003 500ms 无新控制命令自动停车并退出 ready。
- LINK-004 `SetMode(0/1/2)` 退出 Link，恢复 PS2。
- TELEM-001 每 100ms 发送 16 字节遥测事件帧。
- TELEM-002 遥测含模式、标志、油门、转向、距离、红外、循迹、偏航、左右轮速。
- TELEM-003 `GetStatus` 响应 = 结果码 + 16 字节遥测。
- TELEM-004 所有多字节字段大端序；距离无效为 0xFFFF。
- UI-001 OLED 每 250ms 刷新，8 行，每行 ≤21 字符。
- UI-002 akeman 显示模式、连接、ready、距离、红外、油门、转向、偏航、level、循迹、避障状态、轮速。
- UI-003 arcade 显示模式、连接、ready、距离、油门、转向、level、循迹误差、引脚。
- SAFE-001 `ready=false` 时电机停、转向回中。
- SAFE-002 手动/Link 失联立即停车；循迹/自动默认也停车，可配。
- SAFE-003 所有输出限幅 -100..100；舵机脉宽夹在配置范围。
- SAFE-004 未知模式回到手动并停车。
- SAFE-005 协议 CRC/尾字节错误丢帧并重同步。
- SAFE-006 控制路径禁止堆分配。
- SAFE-007 避障状态机不可死锁；超时必返回 Idle。
- CFG-001 控制参数集中在各自 `config.go`。
- CFG-002 协议可在线设置 mode/level/PID/舵机。
- CFG-003 配置变更需记录到文档与验证清单。

**非功能需求 NFR**

- NFR-001 akeman Flash ≤63,000 字节；arcade ≤62,000 字节。
- NFR-002 RAM ≤12,288 字节。
- NFR-003 基础调度 10ms；控制 20ms；输入/声呐 50ms；遥测 100ms；OLED 250ms。
- NFR-004 I2C 400kHz；若实车不稳定可回退 100kHz 并将 OLED 调到 500ms。
- NFR-005 纯逻辑包可在电脑上 `go test`，不依赖 `machine`。
- NFR-006 协议解析在噪声/截断/错误 CRC 下能重同步。
- NFR-007 两车可独立编译、独立烧录，互不依赖构建标签。
- NFR-008 文档可让新开发者完成构建、烧录、调试与参数调整。

**接口需求 IF**

- IF-001 两车引脚表见 `docs/hardware.md`，以 `app/stm32/*/main.go` 为准。
- IF-002 UART 帧：`AA 55 VER TYPE DEV CMD SEQ LEN PAYLOAD CRC8 ED`。
- IF-003 命令表见 `docs/protocol.md`；`SetPulse` 参数单位为微秒（500–2500）。
- IF-004 遥测 16 字节布局见 `docs/protocol.md`。
- IF-005 上位机 CLI：`host/ioctrl`。
- IF-006 上位机 GUI：`host/gui`（Python，需 `pyserial`、`matplotlib`）。
- IF-007 蓝牙：HC-05 115200，从机模式，配对码 1234。

**状态机与数据字典**

- 模式转换表：Manual/Tracker/Auto/Link 的进入/退出条件。
- 避障状态表：Idle/Stop/ScanServo/Settle/Measure/Decide/Turn/SettleAfterTurn/Cooldown。
- 遥测字段表、结果码表、配置字段表。

**验收与追溯**

- AC-001..AC-012，逐条对应实车/编译/测试。
- 追溯矩阵：每个 FR 对应实现文件、测试或实车检查项。
- “现状基线 vs 目标差异”表：level 缩放、转向增益、弧线转向、扫描 300ms、失联停车、按键统一、协议替换。

- [ ] **Step 3: 校验文档**

Run:

```bash
test -s docs/analysis.md && test -s docs/requirements.md
grep -n "FR-\|NFR-\|HR-\|IF-\|AC-" docs/requirements.md | head -20
```

Expected: 文件非空；ID 存在。

- [ ] **Step 4: 提交**

```bash
git add docs/analysis.md docs/requirements.md
git commit -m "docs: add code analysis and detailed requirements baseline"
```

---

## Task 14: 实现说明、协议、硬件与验证文档

**Files:**
- Create: `docs/implementation.md`
- Create: `docs/protocol.md`
- Create: `docs/hardware.md`
- Modify: `docs/verification.md`

**Interfaces:**
- Consumes: 已完成的代码、Task 13 的 FR/HR/IF 编号。
- Produces: 可独立阅读的实现/协议/硬件/验证资料。

- [ ] **Step 1: 写 `docs/implementation.md`**

章节：

1. 阅读指南与文件地图。
2. 两车启动顺序（逐行说明 `main.go` 的 setup）。
3. 10ms 调度与任务表；为什么不是多 Ticker。
4. 控制数学：差速/阿克曼公式、level 单次缩放、转向增益、PID、偏航。
5. 模式实现：手动、循迹、自动、Link；状态转换。
6. 避障状态机：状态表、扫描时序、IR 融合、45° 优先、弧线/坦克、冷却。
7. 协议调用链：UART 接收 goroutine → 命令通道 → 主循环 → 响应；遥测。
8. OLED 仪表盘排版。
9. 构建、烧录、串口调试、上位机命令。
10. 参数调优：PID、SteeringGainPct、避障阈值/时长。
11. 常见问题与排查（链接 `docs/hardware.md`）。
12. 关键代码段带中文注释（至少覆盖 `pkg/car` 与协议编解码）。

- [ ] **Step 2: 写 `docs/protocol.md`**

必须包含：

- 帧格式表、字段说明、最大长度。
- CRC-8/ATM：多项式、初值、覆盖范围、计算示例。
- 金帧：`ping` 请求 = `AA 55 01 01 00 01 01 00 35 ED`。
- 设备/命令表：System/Chassis/Steering/Sonar/Tracker/IMU。
- 载荷定义：
  - `Chassis.SetDrive`：`throttle i8, turn i8`。
  - `Chassis.SetWheel`：`left i8, right i8`。
  - `Chassis.SetPID`：`kp i16, ki i16, kd i16`（原始系数）。
  - `Steering.SetAngle`：`channel u8, angle u8`。
  - `Steering.SetPulse`：`channel u8, pulse_us u16`（500–2500）。
  - `Sonar.Read`：响应 `distance_mm u16`，0xFFFF 无效。
  - `Tracker.Read`：响应 `error i16, mask u16`。
  - `IMU.ReadYaw`：响应 `yaw_centideg i32`。
- 响应：首字节结果码；`GetStatus` = 结果码 + 16 字节遥测。
- 遥测 16 字节字段表与标志位。
- Link 模式：进入/退出、500ms 超时、PS2 优先级。
- 时序图（文本）：主机 SetMode(3) → SetDrive → 固件遥测；超时停车。
- 上位机映射：Go CLI 子命令、Python `protocol.py` API。

- [ ] **Step 3: 写 `docs/hardware.md`**

必须包含：

- 两车引脚表（UART、LED、电机、编码器、超声波、红外、PS2、循迹、I2C、OLED、PCA9685、MPU）。
- 接线说明：L298N/PCA9685/OLED/MPU/PS2/HC-SR04/HC-05；共地与供电注意事项。
- 舵机标定：中位、左右极限、`TurnMinPulseNs/TurnMaxPulseNs` 调整方法。
- 电机方向：若前进方向相反，交换 AIN1/AIN2 或 BIN1/BIN2。
- 编码器：TIM2/TIM3 通道对应关系；上拉与滤波。
- I2C：地址扫描、总线恢复、400kHz 线长限制。
- PS2：3.3V 供电、时钟延时、克隆手柄兼容性。
- 超声波：安装高度、盲区、回波 -1 处理。
- 常见故障表：现象/原因/排查步骤。

- [ ] **Step 4: 扩充 `docs/verification.md`**

加入：

- 构建命令与 `-size short` 记录表（基线/每阶段/最终）。
- 单元测试命令与覆盖项。
- 实车清单 12 项，表格列：编号、项目、步骤、预期、结果、记录人/日期。
- 未通过项模板：现象、复现步骤、怀疑原因、下一步。

- [ ] **Step 5: 校验文档**

Run:

```bash
test -s docs/implementation.md && test -s docs/protocol.md && test -s docs/hardware.md
grep -n "AA 55 01 01 00 01 01 00 35 ED" docs/protocol.md
grep -n "SetPulse" docs/protocol.md
```

Expected: 文件非空；金帧与 SetPulse 说明存在。

- [ ] **Step 6: 提交**

```bash
git add docs/implementation.md docs/protocol.md docs/hardware.md docs/verification.md
git commit -m "docs: add implementation, protocol, hardware and verification guides"
```

---

## Task 15: `CLAUDE.md` 与项目技能

**Files:**
- Create: `CLAUDE.md`
- Create: `.claude/skills/stm32-tinygo-car/SKILL.md`
- Create: `.claude/skills/stm32-tinygo-car/references/pinout.md`
- Create: `.claude/skills/stm32-tinygo-car/references/protocol.md`
- Create: `.claude/skills/stm32-tinygo-car/references/troubleshooting.md`
- Create: `.claude/skills/stm32-tinygo-car/references/control-tuning.md`

**Interfaces:**
- Consumes: 全部文档与代码。
- Produces: Claude Code 自动加载的项目提示词 + 可按需调用的项目技能。

- [ ] **Step 1: 写 `CLAUDE.md`**

```markdown
# CLAUDE.md

本仓库是两台基于 STM32F103C8T6（Blue Pill）的 TinyGo 小车固件。

## 项目事实

- 模块路径：`github.com/zombie-k/tinygo`
- 入口：
  - `app/stm32/akeman`：前轮转向 + 后轮差速 + MPU6050 + 自动避障
  - `app/stm32/arcade`：左右轮差速
- 共享纯逻辑：`pkg/car`（不得导入 `machine`）
- 协议：`pkg/protocol`（固件与上位机共用）
- 文档：`docs/requirements.md`、`docs/implementation.md`、`docs/protocol.md`、`docs/hardware.md`、`docs/verification.md`

## 黄金命令

```bash
go test ./pkg/car ./pkg/protocol ./pkg/tool
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
tinygo flash -target=bluepill ./app/stm32/akeman
tinygo flash -target=bluepill ./app/stm32/arcade
python3 -m py_compile host/gui/protocol.py host/gui/ui.py host/gui/pid.py host/gui/simulator.py
```

## 硬约束

- akeman 重构前 Flash 62,804/65,536；重构后不得超过 63,000 字节。arcade 不得超过 62,000 字节。每次改动报告 `-size short`。
- `pkg/car`、`pkg/protocol` 不得导入 `machine`；控制路径不得堆分配。
- 两车独立编译、独立烧录；不得引入 `Board` 抽象或构建标签。
- 不修改 `test/`、`terminal/`、`stm32/`、`xiangqian5/`、`examples/`、`sensor/display` 等遗留目录。
- 所有 Go 文件必须 `gofmt`；注释/文档用中文，标识符用英文。
- 控制参数未经实车验证，不得声称“已调好”。

## 改动工作流

1. 先读 `docs/requirements.md` 与相关实现说明。
2. 纯逻辑改动先在 `pkg/car` 写失败测试，再实现、再跑 `go test`。
3. 硬件相关改动同步更新 `docs/hardware.md` 与 `docs/verification.md` 清单。
4. 改完执行：`gofmt -l`、`go test`、两车 `tinygo build -size short`。
5. 记录 Flash/RAM；超限按设计规格第 11 节降级顺序处理。
6. 涉及协议时同步 `pkg/protocol`、`host/link`、`host/ioctrl`、`host/gui/protocol.py` 与 `docs/protocol.md`。

## 常见陷阱

- akeman 旧代码油门 `level` 二次缩放；新模式层只缩放一次。
- L298N 旧代码把 `-1` 当哨兵忽略；已修，勿恢复。
- PS2 读取约 3ms，勿在中断或 I2C 事务中调用。
- OLED 全屏刷新在 400kHz 下约 23ms；不要放在 20ms 控制路径里。
- 超声 `GetDistance()` 返回 -1 表示无新数据，不是 0mm。
- 舵机脉宽：超声波 0.5–2.5ms，前轮 1.166–1.833ms，不可混用。
- 改协议时先更新金帧测试 `AA 55 01 01 00 01 01 00 35 ED`。

## 验证与诚实

- 没有实车结果，只能写“编译/单测通过”，不能写“实车验证通过”。
- 所有未通过项写入 `docs/verification.md`，不要隐藏。
- 若发现设计规格与实现冲突，先更新规格，再改代码。

## 参考

- 需求：`docs/requirements.md`
- 实现：`docs/implementation.md`
- 协议：`docs/protocol.md`
- 硬件：`docs/hardware.md`
- 技能：`.claude/skills/stm32-tinygo-car/SKILL.md`
```

- [ ] **Step 2: 写 `.claude/skills/stm32-tinygo-car/SKILL.md`**

```markdown
---
name: stm32-tinygo-car
description: Use when working on this repository's STM32F103C8T6 TinyGo car firmware — building, flashing, debugging PS2/servo/motor/ultrasonic/MPU/OLED, changing the UART protocol, or tuning control parameters.
---

# STM32 TinyGo 双车技能

## 何时使用

- 修改 `app/stm32/akeman` 或 `app/stm32/arcade`
- 修改 `pkg/car`、`pkg/protocol`
- 排查 PS2、PCA9685、L298N、HC-SR04、MPU6050、OLED、UART/蓝牙问题
- 调整 PID、避障、转向、速度参数
- 更新上位机 `host/*`

## 工作流

1. 读 `CLAUDE.md` 与 `docs/implementation.md` 的相关章节。
2. 纯逻辑先在 `pkg/car` 写测试；协议先改 `pkg/protocol` 测试。
3. 改完跑：
   ```bash
   go test ./pkg/car ./pkg/protocol ./pkg/tool
   tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
   tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
   ```
4. 记录 Flash/RAM；akeman ≤63KB。
5. 需要实车时，按 `docs/verification.md` 清单逐项验证；没有结果不要声称通过。

## 烧录

```bash
tinygo flash -target=bluepill ./app/stm32/akeman
tinygo flash -target=bluepill ./app/stm32/arcade
```

## 安全

- 上电先确认 `ready=false`，电机不会转。
- 架起车轮再测试新的油门/转向参数。
- 舵机脉宽不要超出硬件范围。
- 修改协议后，先用 `host/ioctrl ping` 验证链路。

## 参考

- `references/pinout.md`
- `references/protocol.md`
- `references/troubleshooting.md`
- `references/control-tuning.md`
- 完整文档：`docs/`
```

- [ ] **Step 3: 写技能 references**

`references/pinout.md`：两车引脚表（与 `docs/hardware.md` 相同，可精简）。

`references/protocol.md`：帧格式、金帧、命令速查、遥测字段；指向 `docs/protocol.md` 详解。

`references/troubleshooting.md`：至少覆盖：

| 现象 | 可能原因 | 排查 |
|---|---|---|
| I2C 卡死/OLED 不亮 | 总线死锁、地址错、供电 | `RecoverI2C`、扫地址 0x3C/0x40/0x68、共地 |
| PS2 无连接 | 3.3V 供电、时序、克隆手柄 | 降低时钟、检查 DAT 上拉、重试握手 |
| 电机不转/方向反 | 方向引脚、PWM 通道、`-1` 哨兵 | 单轮测试、交换 AIN/BIN |
| 舵机抖动/打到极限 | 脉宽超限、供电不足 | 限制 1.166–1.833ms、独立 5V |
| 超声波一直 -1 | DWT 未使能、Echo 接错、无回波 | 检查 DWT、Trig/Echo、遮挡 |
| 循迹反向 | 传感器低有效、权重方向 | `GetMask`、交换权重 |
| 避障原地打转 | 扫描角度/偏航符号/阈值 | 看遥测 dist/yaw、切换坦克/弧线 |
| Flash 超限 | 字符串格式化/重复代码 | 用 `tool.Itoa`、减 OLED 行、降遥测频率 |

`references/control-tuning.md`：

- `level` 0..90，先低后高。
- `SteeringGainPct` 100 起步，过灵降低。
- 循迹 PID：先 Kp，后 Kd；默认 300/0/800，Kd 过大易抖。
- 避障：`ThresholdMM` 350；`SettleMs` 300；`ArcThrottle` 60；`TurnMode` Arc/Tank。
- 每次只改一个参数，记录到 `docs/verification.md`。

- [ ] **Step 4: 校验 Claude Code 识别**

Run:

```bash
test -f CLAUDE.md
test -f .claude/skills/stm32-tinygo-car/SKILL.md
head -5 .claude/skills/stm32-tinygo-car/SKILL.md
```

Expected: 文件存在；SKILL 前 5 行包含 YAML frontmatter 的 `name:` 与 `description:`。

- [ ] **Step 5: 提交**

```bash
git add CLAUDE.md .claude/skills/stm32-tinygo-car
git commit -m "docs: add CLAUDE.md and stm32 tinygo car skill"
```

---

## Task 16: 清理、全量验证与交付

**Files:**
- Delete: `pkg/dwt/dwt.go`
- Modify: `docs/verification.md`（最终结果与实车清单）
- Modify: `docs/superpowers/specs/2026-11-22-stm32f103-tinygo-car-refactor-design.md`（仅在实现偏离时）

- [ ] **Step 1: 删除死文件**

```bash
git rm pkg/dwt/dwt.go
```

确认 `pkg/dwt/dwt_fix_coldstart.go` 仍保留全部实现。

- [ ] **Step 2: 全量格式化与测试**

Run:

```bash
gofmt -l pkg/car pkg/protocol pkg/tool sensor/motor sensor/tracking app/stm32 host/link host/ioctrl
go test ./pkg/car ./pkg/protocol ./pkg/tool
go build ./host/link ./host/ioctrl
python3 -m py_compile host/gui/protocol.py host/gui/ui.py host/gui/pid.py host/gui/simulator.py
```

Expected:

- `gofmt -l` 无输出（若有，执行 `gofmt -w` 后重跑）。
- 测试全部 PASS。
- host 包编译通过。
- Python 语法检查通过。

- [ ] **Step 3: 两车最终编译与尺寸**

Run:

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman_final.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade_final.elf ./app/stm32/arcade
```

Expected:

- 两车编译成功。
- akeman Flash ≤63,000 字节；arcade ≤62,000 字节。
- 把 code/data/bss/Flash/RAM 写入 `docs/verification.md` 的“最终”表。

若超限，按顺序执行并重新记录：

1. 确认没有残留 `strconv` 导入。
2. 精简 OLED 固定行或把刷新降到 500ms。
3. 遥测降到 200ms。
4. 暂停并告知用户：需要换 STM32F103CBT6 或裁剪功能，等待决策。

- [ ] **Step 4: 协议端到端自检（无实车可用回环替代）**

若用户提供串口设备：

```bash
go run ./host/ioctrl -p /dev/rfcomm0 ping
go run ./host/ioctrl -p /dev/rfcomm0 status
go run ./host/ioctrl -p /dev/rfcomm0 mode 3
go run ./host/ioctrl -p /dev/rfcomm0 drive 0 0
```

Expected: 收到 `RSP ... result=0`；`status` 打印遥测字段。没有设备则记录“未执行”。

- [ ] **Step 5: 更新验证文档并提交**

在 `docs/verification.md` 中填写：

- 单元测试结果（PASS/FAIL）。
- 两车最终尺寸。
- 实车清单状态（未执行/通过/失败）。
- 已知问题与后续动作。

提交：

```bash
git add pkg/dwt docs/verification.md
git commit -m "chore: remove dead dwt file and record final verification"
```

- [ ] **Step 6: 交付说明**

向用户输出：

- 最终 Flash/RAM 表。
- 已修复问题列表。
- 需要实车验证的清单（`docs/verification.md`）。
- 仍未验证/未完成项，不得省略。

---

## Spec 覆盖自审

| 规格章节 | 对应任务 |
|---|---|
| 1 现状与问题 | Task 1、Task 13 |
| 2 目标/非目标 | 全局约束、Task 13 |
| 3 已确认决策 | 全局约束 |
| 4 目标架构 | Task 2–10 |
| 5 调度 | Task 9、Task 10 |
| 6 控制 | Task 2–5、Task 9、Task 10 |
| 7 避障 | Task 6、Task 10 |
| 8 协议/上位机 | Task 8、Task 11、Task 12 |
| 9 文档/提示词 | Task 13、Task 14、Task 15 |
| 10 测试/验证 | Task 2–8、Task 16 |
| 11 资源预算 | Task 1、Task 9、Task 10、Task 16 |
| 12 风险 | Task 13、Task 16 |
| 13 实施阶段 | 本计划任务顺序 |
| 14 引脚附录 | Task 14 |
| 15 验收标准 | Task 16、Task 13 |

## 占位符扫描

本计划不包含 `TBD`、`TODO`、“稍后实现”或“类似 Task N”的代码省略。若执行中发现规格与代码不一致，按 `CLAUDE.md` 要求先更新规格，再更新本计划对应任务，最后改代码。

## 类型一致性检查

- `ServoConfig` 字段：`MinPulseNs/MaxPulseNs/PeriodUs/TickResolution` 在 Task 2、Task 9、Task 10 一致。
- `TrackerConfig` 字段：`MaxTurnMin/MaxTurnMax/TurnPerLevel/PID` 在 Task 4、Task 5、Task 9、Task 10 一致。
- `AvoidConfig/AvoidInput/AvoidOutput` 在 Task 6、Task 10 一致；`ScanAngles` 使用 `[AvoidScanCount]int`，配置字面量 `[4]int` 合法。
- 协议常量 `MaxPayload=32`、`MaxFrameLen=42`、`FrameOverhead=10` 在 Task 8、Task 11、Task 12 一致。
- `SetPulse` 在所有固件与上位机中均使用**微秒**（500–2500），固件乘以 1000 转纳秒。
- `Tracker.GetMask()` 返回 `uint16`；遥测 `TrackerMask` 为 `uint16`。
- `PID` 在线参数为原始 `int16` 系数，不乘 1000；GUI 已同步。





