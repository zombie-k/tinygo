# TT Firmware Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Unify PCB pins on Tracking5=PC14, then add `firmware/tt` (AkeMan shell, Arcade chassis, open-loop, no encoders).

**Architecture:** One PCB pin table (`board.Akeman`, `board.Arcade = Akeman`). TT entry cloned from akeman with config/io diffs only; shared `control`/`driver`/`comm`.

**Tech Stack:** TinyGo bluepill, existing firmware layout.

**Spec:** `docs/superpowers/specs/2026-11-25-tt-firmware-design.md`

## Global Constraints

- Tracking5 = PC14 for all cars; no PC1 line sensor.
- TT: `CHASSIS_ARCADE`, `Speed.Enabled=false`, no encoder init, `HasSteeringServo=false`, Auto/IMU on.
- Do not add new ChassisKind.

## Review Focus

- Open-loop path does not stall-latch without encoders.
- Steering channel not written when `HasSteeringServo=false`.
- Flash/build scripts include tt.

## Task 1: Unify board pins

- [x] Set `Akeman.Tracking5 = PC14`; `Arcade = Akeman`; update board/akeman/arcade comments & READMEs.
- [x] Update design spec pin constraint.

## Task 2: Add `firmware/tt`

- [x] Copy akeman → tt; retarget package comments, OLED "tt", version.
- [x] Config: Arcade chassis, open-loop, no steering servo, keep Auto/IMU; `pins = board.Akeman`.
- [x] io: skip encoder construct/read; skip steering servo writes.

## Task 3: Scripts & docs + verify

- [x] `build-cars.sh` + `flash-tt.sh`; README entry for tt.
- [x] `tinygo build ./firmware/tt` (+ akeman/arcade) within flash budget.
