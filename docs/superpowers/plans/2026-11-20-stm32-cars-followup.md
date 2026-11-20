# STM32 Dual-Car Follow-up Plan

> **Goal:** Apply user decisions (Arcade steering, naming/telemetry clarity, optional avoid split) and produce deep review + implementation notes + requirements-from-code.

**Architecture:** Keep package-main entries; extract AkeMan avoid FSM to same-package `avoid.go` if coupling stays via package vars.

## Tasks

1. Arcade: enable `servoCtl.SetPulse(TurnChannel, …)` in `UpdateCarState`
2. Both cars: motor boot log → `L298N driver` (+ TODO if PCB silkscreen says TB6612)
3. AkeMan: keep telemetry `uart.Write` commented; explicit comment
4. AkeMan: move avoid FSM helpers to `avoid.go` (same package)
5. Deep-read formal deps → docs 04/05/06 (+ store mirror)
6. `tinygo build` both targets; commit; push
