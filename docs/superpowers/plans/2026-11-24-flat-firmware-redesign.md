# Flat Firmware Redesign Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Flatten the claude-copied firmware into shared drivers + thin `car` + slim per-car entry so the 10ms loop is readable and drivers are fully testable.

**Architecture:** Shared `firmware/drivers/*` (one package per device), `firmware/car` with only `state.go` + `avoid.go`, each car keeps thin `hw.go` for Init/IO only; main owns orchestration. Protocol stays in `pkg/protocol`.

**Tech Stack:** TinyGo 0.44, bluepill/STM32F103, Go 1.25 host tests, TB6612/PCA9685/PS2/oleddma/DWT.

**Spec:** `docs/superpowers/specs/2026-11-24-flat-firmware-redesign-design.md`

## Global Constraints

- `tinygo build -target=bluepill` for akeman/arcade; Flash ≤63KB.
- Clear `CGO_*` in flash/build scripts.
- Host `go test` for pure logic; `//go:build tinygo` for register code.
- Do not reintroduce deep control/comm frameworks.
- Keep invalid sonar = blocked, motor Calib, bak PS2/oleddma/DWT behavior.

## Review Focus

- Disarm/stop must zero motors even if avoid mid-turn.
- Invalid DistValid must not choose a “clear” sector.
- OLED DMA must not block motor writes (i2cbus preempt).
- Examples must import `firmware/drivers/...` (no `internal` ban).
- Arcade builds with Auto/IMU disabled via config flags.

---

### Task 1: Create `firmware/car` (merge control)

**Files:**
- Create: `firmware/car/state.go`, `firmware/car/avoid.go`, `firmware/car/state_test.go`, `firmware/car/avoid_test.go`
- Delete later: `firmware/internal/control/*`

- [ ] Step 1: Port types + Update/safety/manual/tracker/speed/mix into `state.go` (one package `car`)
- [ ] Step 2: Port `avoid.go` with invalid-echo=0 and settle echo wait
- [ ] Step 3: Port/adapt tests; `go test ./firmware/car` green
- [ ] Step 4: Commit

### Task 2: Flatten drivers to `firmware/drivers`

**Files:**
- Move: `firmware/internal/drivers/*` → `firmware/drivers/*`
- Flatten: fold `ps2/buttons` into `ps2` if trivial; cars use `oleddma` only
- Update imports across firmware/host/examples

- [ ] Step 1: `git mv` drivers; fix import paths
- [ ] Step 2: Ensure each driver has `*_test.go` for pure logic (add missing)
- [ ] Step 3: `go test ./firmware/drivers/...` (host-testable packages)
- [ ] Step 4: Commit

### Task 3: Slim AkeMan entry

**Files:**
- Rewrite: `firmware/akeman/main.go`, `hw.go`, `pins.go`, `ui.go`, `uart.go`
- Remove: fat `hardware.go` / `config.go` split as needed (pins+calib in pins.go)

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

### Task 5: Examples + scripts + docs

**Files:**
- Update: `firmware/examples/**` imports to `firmware/drivers`
- Ensure examples: motor, servo, ps2, oleddma, sonar, tracking, encoder, mpu6050
- Update: `scripts/build-*.sh`, `docs/motor-calibration.md` paths if needed

- [ ] Step 1: Fix example imports; build motor/ps2/oleddma/servo
- [ ] Step 2: `scripts/test.sh` points at `./firmware/car` and drivers
- [ ] Step 3: Commit + push `cursor/tinygo_refactor`

## Done when

- Design goals met; akeman/arcade + key examples build; car/drivers tests pass; branch pushed.
