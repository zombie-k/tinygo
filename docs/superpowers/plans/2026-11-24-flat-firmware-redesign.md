# Flat Firmware Redesign Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

> **Status（2026-11-24）：已落地。** 细节以设计稿 **As-built** 与 canonical
> `docs/*.md` 为准。包名落地为 `firmware/driver`（单数）、`sonar`/`line`、
> 单一 `oled`；车入口为 `io.go`（非 `hw.go`）；`car` 为多文件扁平包。

**Goal:** Flatten the claude-copied firmware into shared drivers + thin `car` + slim per-car entry so the 10ms loop is readable and drivers are fully testable.

**Architecture（落地）：** Shared `firmware/driver/*`，`firmware/car`（多文件纯包），
每车 `main/config/io/ui/uart`；协议留在 `pkg/protocol`。

**Tech Stack:** TinyGo 0.44, bluepill/STM32F103, Go 1.25 host tests, TB6612/PCA9685/PS2/oled/DWT.

**Spec:** `docs/superpowers/specs/2026-11-24-flat-firmware-redesign-design.md`

## Global Constraints

- `tinygo build -target=bluepill` for akeman/arcade; Flash ≤63KB.
- Clear `CGO_*` in flash/build scripts.
- Host `go test` for pure logic; `//go:build tinygo` for register code.
- Do not reintroduce deep control/comm frameworks.
- Keep invalid sonar = blocked, motor Calib, bak PS2/oled/DWT behavior.

## Review Focus

- Disarm/stop must zero motors even if avoid mid-turn.
- Invalid DistValid must not choose a “clear” sector.
- OLED DMA must not block motor writes (i2cbus preempt).
- Examples must import `firmware/driver/...` (no `internal` ban).
- Arcade builds with Auto/IMU disabled via config flags.

---

### Task 1: Create `firmware/car` (merge control)

**Files:**
- Create: `firmware/car/state.go`, `firmware/car/avoid.go`, `firmware/car/state_test.go`, `firmware/car/avoid_test.go`
- Delete later: `firmware/car/*`

- [ ] Step 1: Port types + Update/safety/manual/tracker/speed/mix into `state.go` (one package `car`)
- [ ] Step 2: Port `avoid.go` with invalid-echo=0 and settle echo wait
- [ ] Step 3: Port/adapt tests; `go test ./firmware/car` green
- [ ] Step 4: Commit

### Task 2: Flatten drivers to `firmware/driver`（已完成）

**Files:**
- Move: `firmware/internal/drivers/*` → `firmware/driver/*`
- Rename：`oleddma`→`oled`，`ultrasonic`→`sonar`，`tracking`→`line`；
  `ButtonState` 并入 `ps2`；删除阻塞轮询 OLED
- Update imports across firmware/host/examples

- [x] Step 1: `git mv` drivers; fix import paths
- [x] Step 2: Ensure each driver has `*_test.go` for pure logic (add missing)
- [x] Step 3: `go test` host-testable packages under `./firmware/driver/...`
- [x] Step 4: Commit

### Task 3: Slim AkeMan entry

**Files:**
- Rewrite: `firmware/akeman/main.go`, `hw.go`, `pins.go`, `ui.go`, `uart.go`
- Remove: fat `io.go` / `config.go` split as needed (pins+calib in pins.go)

- [ ] Step 1: `hw.go` = Init + ReadSensors + Apply only
- [ ] Step 2: `uart.go` = mailbox decode + minimal command switch (stop/arm/mode/drive/telem)
- [ ] Step 3: `main.go` 10ms loop wires hw + car + uart
- [ ] Step 4: `tinygo build ./firmware/akeman` green
- [ ] Step 5: Commit

### Task 4: Slim Arcade entry

**Files:**
- Same pattern under `firmware/arcade/`

- [ ] Step 1–4: mirror Task 3 with differential cfg
- [ ] Step 5: Commit

### Task 5: Examples + scripts + docs（已完成）

**Files:**
- Update: `firmware/examples/**` imports to `firmware/driver`
- Examples：`oled`、`oled_demo`、`bluetooth`、`ps2`、`motor`、`sonar`、`line`、
  `mpu6050`、`servo`、`servo_ps2`、`encoder`
- Update: `scripts/build-*.sh`、`scripts/test.sh`、canonical `docs/*`

- [x] Step 1: Fix example imports; build key examples
- [x] Step 2: `scripts/test.sh` points at `./firmware/car` and drivers
- [x] Step 3: Commit + push `cursor/tinygo_refactor`

## Done when

- Design goals met; akeman/arcade + key examples build; car/driver tests pass; branch pushed.
  （2026-11-24：满足；文档 As-built 已回填。）
