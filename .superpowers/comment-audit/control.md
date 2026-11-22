# control 注释补全报告

## 状态

- 状态：完成。
- 范围：`firmware/internal/control/` 下全部 16 个 `.go` 文件（10 个实现文件 + 6 个测试文件）。
- 约束：只改注释；token 级对比确认代码、常量、签名、测试断言均未变化。
- 提交：`docs(control): 补全中文原理与代码逻辑注释`。

## 覆盖文件

| 文件 | 注释重点 |
|------|----------|
| `types.go` | 包级职责/输入输出/单位/安全不变量；全部导出类型、常量、字段的用途与量纲；`NewState` 初始状态 |
| `math.go` | Arcade/Ackermann/Tank 混控公式；`TurnPulseNs` 分段线性与端点夹紧 |
| `pid.go` | 整数 PID 公式、×1000 增益约定、积分限幅；`Reset`/`SetPID` 语义 |
| `line.go` | 五路权重 `[-200,-100,0,100,200]`、正=线在右、逻辑有效输入、镜像取反、丢线 ±300 与计时 |
| `tracker.go` | PID 输出除回 1000、转向上限 `clamp(level*2,30,100)`；`cfg` 未使用的事实 |
| `safety.go` | PS2 三连败（≈150ms）、Link 500ms 超时基准、Stop 锁存、SetMode 复位、权限表、最终门控 |
| `avoid.go` | 相位顺序、扫描角 `[180,135,45,0]`、Stopping 100ms、Settle/Cooldown、IR 融合、45° 滞回、全阻塞 180°、yaw/时间兜底、disarm 复位 |
| `mode.go` | `UpdateSafety → 按键/模式/level → 模式输出 → ApplySafety` 固定顺序；按键电平/边沿语义；各模式输出 |
| `manual.go` | `RY*level/100`、`LX*SteeringGainPct/100`、IR 前向限速、`LY→0..180` 声呐映射 |
| `link.go` | 只用 `Host.DriveSet/WheelSet`；WheelSet 优先；锁存由 comm 负责；`SonarAngle=-1` 保持舵机 |
| 测试文件 6 个 | 每个测试/测试组 1 行中文说明验证行为；测试名保持英文 |

说明：仓库当前没有独立的 `tracker_test.go`、`manual_test.go`、`link_test.go`；其覆盖分别位于 `line_test.go`（`TrackerTurn`）和 `mode_test.go`（手动/Link）。

## 公式与算法清单

- **Arcade 混控**：`left=throttle+turn`，`right=throttle-turn`；任一侧绝对值 >100 时按 `max(|left|,|right|)` 等比缩放，再 `Clamp100`。
- **Ackermann 混控**：`turn>0` 右转内轮右：`left=t`，`right=t*(100-u)/100`；`turn<0` 左转内轮左：`left=t*(100+u)/100`，`right=t`。反转时 `t<0`，公式按幅值同样成立。
- **坦克转向**：左转 `left=-speed,right=+speed`，右转相反；舵机应回中。
- **舵机脉宽**：`center=MidPulseNs+TrimNs`；`t<0` 时 `center+t*(center-MinPulseNs)/100`，`t>0` 时 `center+t*(MaxPulseNs-center)/100`；最终夹到 `[MinPulseNs,MaxPulseNs]`，单位 ns。
- **PID**：`u=Kp·e+Ki·Σe+Kd·(e-e_prev)`；增益 ×1000，输出 ×1000；每步先累加积分再夹到 `±maxIntegral`。
- **循迹误差**：下标 0..4 左→右权重 `[-200,-100,0,100,200]`；多路有效取平均并返回 active 计数；`LineTracking1Rightmost` 整体取反；丢线沿 `LastError` 符号输出 ±300，并返回丢线时长。
- **循迹转向**：`raw=PID/1000`；`maxTurn=clamp(level*2,30,100)`；输出夹到 `±maxTurn`。
- **安全状态**：优先级 `FAILSAFE > READY > DISARMED`；门控条件 `Armed && !Failsafe`；PS2 连续 3 次失败锁存 `PS2Lost`（50ms 节拍约 150ms）；Link 超时基准 `max(LastDriveMs, LinkStartMs) + LinkTimeoutMs`；Stop 锁存 `Disarmed`；START 清全部锁存并武装；进入 Link 清锁存但保持 disarm。
- **HostAllows**：Read/Stop 总是允许；Tune 仅未武装或 Link；Drive 仅 Link（comm 还要求已武装）；未知权限拒绝。
- **避障 FSM**：`Idle → Stopping(100ms) → ScanSet → ScanSettle(ScanSettleMs，默认 250ms) → ScanSample`（扫描角 `180,135,45,0`）`→ Choose → Turn → Cooldown(AvoidCooldownMs，默认 300ms) → Idle`；无效回波记 999mm；IR 否决整侧两扇区；最佳为 90° 但 45° 落后不超过滞回时优先 45°；全部扇区低于阈值转 180°（默认左，仅右 IR 时右）；转向结束判据 `delta=(yaw-start)*YawSign` 且 `|delta| ≥ target-tolerance`，否则时间兜底；disarm 立即复位。
- **模式仲裁**：`UpdateSafety → 按键/模式/level → 模式输出 → ApplySafety`；模式切换一律 disarm、清 PID/循迹/避障；未知模式回退 Manual。
- **手动**：`throttle=RY*level/100`；`turn=LX*SteeringGainPct/100`；IR 只把前进油门限到 `IRThrottleLimit`（默认 30），倒车不限；`angle=(LY+100)*180/200`。
- **Link**：只消费 `Host.DriveSet/WheelSet`；WheelSet 优先于 DriveSet；无命令时运动输出为零、`SonarAngle=-1`；锁存与重放由 comm 层负责。

## 发现的问题（未修改）

1. `TrackerTurn(err, level, pid, cfg)` 的 `cfg` 参数未参与计算；已按事实注释为“保留统一调用签名”。若后续不需要按车型调参，可考虑移除。
2. `FailsafeModeChange` 与 `FailsafeProtocol` 在仓库内没有赋值点：control 不设置，comm 也不设置；仅两车 `ui.go` 有显示分支，属当前不可达的展示分支。
3. `SetMode` 进入 Link 时无条件 `Failsafe=false`，会清除任意原因（包括 `Disarmed`/`Protocol`），并非只清 `PS2Lost`。原英文注释表述为只清 PS2 掉线，实际范围更宽；是否为预期需上层确认。已按实际行为注释为“清除所有锁存故障”。
4. `Config.HasSteeringServo` 与 `Config.HasIMU` 仅在两车 `config.go` 赋值，control 与其他固件代码均未读取，属未使用配置字段。
5. 避障 yaw 判据未处理 ±180° 回绕：`delta=(now-start)*YawSign` 直接相减。若转向过程中 yaw 跨越 ±18000，45°/90° 判定可能失真，最终依赖时间兜底；建议后续用最短角差归一化。
6. `UpdateSafety` 中 `LinkTimeoutMs<=0` 会关闭链路超时；与此同时 comm 会持续重放锁存驾驶命令。若配置误设为 0，上位机掉线后车辆可能保持最后命令，属安全配置风险（当前两车均配置 500ms）。
7. `avoidInvalidDistanceMM=999` 与阈值的关系：若 `ObstacleDistThresholdMM>=999`，无效回波会被当成“阻塞”而非“未知”。当前配置阈值为 350mm，不触发该边界。

## 验证结果

- `gofmt -l firmware/internal/control` → 无输出。
- `go test -count=1 ./firmware/internal/control` → `ok github.com/zombie-k/tinygo/firmware/internal/control`。
- 代码未变校验：用 Go scanner 对比 HEAD 与工作区每个文件的非注释 token 流，16 个文件全部 identical（仅注释与空行变化）。
- 未运行两车 `tinygo build`：本任务只改注释，control 包测试通过；入口构建不在本次范围。
