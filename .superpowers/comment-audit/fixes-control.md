# control / comm 注释审查问题修复报告

## 状态

- 状态：完成。
- 范围：`firmware/internal/control` 与 `firmware/internal/comm`，未改动 drivers/apps/host。
- 方法：先补测试（红），再实现（绿）；纯包 TDD。
- 提交：`fix(control): harden Link timeout, mode latches, and host capability checks`。

## 修复清单

### control/safety.go

1. **Link 超时 fail-open**：新增 `defaultLinkTimeoutMs int64 = 500`。`UpdateSafety` 的 Link 分支取
   `timeout := cfg.LinkTimeoutMs; if timeout <= 0 { timeout = defaultLinkTimeoutMs }`，
   误配置为 0/负值不再关闭超时。注释同步为“<=0 时回退默认 500ms，超时永不关闭”。
2. **进入 Link 不再清除全部故障**：`SetMode` 进入 Link 时只清除 `FailsafePS2Lost`，
   `Disarmed`/`LinkLost`/`Protocol` 等锁存保留；仍保持 disarm。`comm.SetReady(true)`
   仍是清空全部锁存并武装的唯一路径。
3. **非法模式锁存**：`SetMode` 对越界模式号（`mode > ModeLink`）回退 Manual 并锁存
   `FailsafeModeChange`（Armed=false）；合法但不支持的 Auto/Link 仍只回退、不额外锁存。
   `FailsafeModeChange` 由此变为可达；`FailsafeProtocol` 仍为保留值。
4. **Link 下 PS2 在线位**：Link 分支每 tick 执行 `st.PS2OK = in.PS2.Present`，供状态/遥测
   反映手柄活性；PS2 丢失不累计失败次数、不触发 failsafe、不影响武装。

### control/mode.go、types.go、line.go

5. **FlagStopped**：`FrameFlags` 新增 `FlagStopped`（bit4）。`handleButtons` 返回
   `stopped`，`Update` 在 SELECT 触发 `Stop` 的帧上置位；`ApplySafety` 保留 Flags，
   因此未武装/故障路径也能把标志送到应用层。重复 SELECT（已 disarm）同样置位。
6. **Line.Active 全模式刷新**：`Update` 在 `UpdateSafety` 之后执行
   `st.Line.Active = lineSensorActive(in.Line)`（新增于 `line.go`），Manual/Auto/Link
   的状态与遥测都能看到实时见线；Tracker 随后由 `UpdateLine` 用同一输入更新，无回归。

### control/tracker.go

7. **移除未使用参数**：`TrackerTurn(err int32, level int16, pid *PID) int16`；更新
   `mode.go`、`line_test.go` 调用与注释，行为不变。

### comm/commander.go

8. **车型能力检查**：`steering`/`imu` 处理器接收 `cfg`。
   - `HasSteeringServo=false` 时 `Steering.Angle/Pulse/Center` 均返回
     `ResultUnsupported` 且不产生 Action（Arcade 不再“OK 但无动作”）。
   - `HasIMU=false` 时 `IMU.ResetYaw` 返回 `ResultUnsupported` 且不产生 Action；
     `ReadYaw` 仍永远允许。
   - 能力检查先于权限检查：已武装的无舵机/无 IMU 车型也报 Unsupported。
9. **SetPID 增益范围**：每个增益按 ×1000 约定校验 `[0,10000]`（`minPIDGain`/`maxPIDGain`）；
   越界返回 `ResultBadParam`，PID 与动作均不变；边界 0 与 10000 接受。
10. **SetPulse 夹紧**：线上 µs 先夹到 `cfg.Servo.MinPulseNs/1000 .. MaxPulseNs/1000`，
    再 ×1000 写入 `Action.A`（ns）。例如 3000µs 在 500..2500µs 标定下变为 2,500,000ns。
11. **Batch.Stop**：`System.Stop` 与 `Chassis.Stop` 被接受时置 `Batch.Stop=true`
    （含已 `FailsafeDisarmed` 的重复 Stop）；应用层可据此清除主机舵机覆盖。
12. **Status bit4**：`statusFlags` 读取 `cfg.HasIMU` 置 bit4（能力位）；bit3（障碍）
    仍为 0，由遥测事件携带。注释与测试同步。

## 新增/更新测试

| 包 | 测试 | 覆盖 |
|----|------|------|
| control | `TestLinkTimeoutZeroUsesDefault` | LinkTimeoutMs=0 → 500ms 超时 |
| control | `TestSetModeLinkEntryKeepsOtherFailsafes` | 进入 Link 仅清 PS2Lost，保留 Disarmed/LinkLost/Protocol |
| control | `TestSetModeInvalidModeLatchesFailsafe` | 越界模式锁存 ModeChange；不支持模式不锁存 |
| control | `TestLinkTracksPS2WithoutFailsafe` | Link 下 PS2OK 跟随 Present，无故障/无计数 |
| control | `TestSelectSetsStoppedFlag` | SELECT 置 FlagStopped（含重复 SELECT），穿过 ApplySafety |
| control | `TestLineActiveTracksInputInAllModes` | Manual/Tracker/Auto/Link 下 Line.Active 实时刷新 |
| control | `TestTrackerTurnSign`、`TestTrackerTurnClampsToLevelRange` | 更新为新签名 |
| comm | `TestSteeringUnsupportedWithoutServo` | 无舵机三条命令 Unsupported、零动作（含已武装） |
| comm | `TestIMUResetUnsupportedWithoutIMU` | 无 IMU ResetYaw Unsupported、零动作；ReadYaw OK |
| comm | `TestPIDGainRangeValidation` | 负值/10001 → BadParam 且状态不变；0/10000 接受 |
| comm | `TestSteeringPulseClampsToServoRange` | 3000µs→上限、100µs→下限，A 为 ns |
| comm | `TestBatchStopFlag` | Ping 不置位；System/Chassis Stop（含重复）置位 |
| comm | `TestStatusIMUBit` | bit4 随 HasIMU，bit3 恒 0 |
| comm | `TestStatusReply` | 期望 flags 增加 bit4 |

测试夹具：`cfg()` 更新为 AkeMan 形态（`HasSteeringServo/HasIMU=true`，
Servo 500..2500µs）；新增 `bareCfg()` 表示 Arcade 形态（无舵机/IMU）。

## 验证结果

- `gofmt -l firmware/internal/control firmware/internal/comm` → 无输出。
- `go test -count=1 ./firmware/internal/control ./firmware/internal/comm` → 两包 ok。
- `go vet ./firmware/internal/control ./firmware/internal/comm` → 无输出。
- 两车构建（`tinygo build -target=bluepill -size short`）：

| 固件 | 修改前 flash/RAM | 修改后 flash/RAM | 变化 |
|------|------------------|------------------|------|
| AkeMan | 34,168 / 4,316 | 34,984 / 4,316 | flash +816，RAM 不变 |
| Arcade | 62,936 / 6,060 | 63,000 / 6,060 | flash +64，RAM 不变 |

  修改前数值由 `git stash` 后重建同 HEAD 确认，与审查基准一致。TinyGo 会把
  control/comm 路径内联进 `main.main`（符号表无独立 control/comm 符号），
  因此增量集中在 `main.main`（+744 B）及内联/outlined 辅助函数，属代码增量的正常表现；
  两车仍远低于 64KB flash 上限。

## 备注

- 应用层未改动。`Batch.Stop` 与 `FlagStopped` 已可供两车入口消费
  （AkeMan 已有 `clearHostOverrides()`），本次按范围限制未接线。
- 能力检查先于权限检查，属有意选择：上位机应能区分“车型没有该硬件”与“当前状态不允许”。
