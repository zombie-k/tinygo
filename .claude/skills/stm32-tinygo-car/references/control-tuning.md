# 控制调参速查

参数集中在各车 `config.go`；默认值如下。所有实车调整都要记录到 `docs/verification.md`。

## 速度与转向

| 参数 | 默认 | 调法 |
|---|---:|---|
| `MaxLevel` | 90 | level 上限；需要更快时提高，注意机械与安全 |
| `LevelStep` | 10 | 三角/叉步进 |
| `SteeringGainPct` | 100 | 手动转向增益；低速过灵/高速过冲时降到 70–80 |
| `ManualObstacleThrottleCap` | 30 | 红外触发时前进油门上限 |
| `LinkTimeout` | 500ms | Link 超时；主机保活间隔应 ≤200ms |
| `StopOnLinkLoss` | true | 非 Link 模式 PS2 失联是否停车 |

- `level` 只在模式输出层缩放**一次**：手动 `throttle = stickY × level / 100`，循迹/避障 `throttle = level`。重构后同一 level 比旧固件快（旧代码二次缩放），需实车确认。
- 起步先低 level（如 30），架空车轮确认方向与限位后再落地。

## 循迹 PID

| 参数 | 默认 | 调法 |
|---|---:|---|
| `Kp` | 300 | 过小压不住线、过大左右摆动 |
| `Ki` | 0 | 有稳态偏移时小幅增加（20–50） |
| `Kd` | 800 | 抑制摆动；过大对噪声敏感、易抖 |
| `MaxIntegral` | 100000 | 积分限幅 |
| `MaxTurnMin` / `MaxTurnMax` | 30 / 100 | 转向限幅上下限 |
| `TurnPerLevel` | 2 | `maxTurn = clamp(level×2, 30, 100)` |

- 先调 `Kp`，再加 `Kd`；`Ki` 最后。
- 在线调整：`./ioctrl pid <kp> <ki> <kd>`（写入后自动 `Reset()`），或在 `host/gui/pid.py` 拖动滑块。
- 丢线时 `err=0`，车辆按 level 直行；当前没有“丢线停车”。
- 符号约定：左侧压线 → err 为正 → 左转；方向相反先检查传感器排线，不要用负 PID 硬改。

## 自动避障（akeman）

| 参数 | 默认 | 调法 |
|---|---:|---|
| `ThresholdMM` | 350 | 触发/调头阈值；场地小可降到 250 |
| `SettleMs` | 300 | 云台到位等待；抖动大时加大 |
| `MeasureTimeoutMs` | 150 | 无回波等待；超时按 999mm 处理 |
| `Prefer45HysteresisMM` | 100 | 45° 优先容差；越大越容易选 45° |
| `ArcThrottle` | 60 | 弧线转向速度；地面滑时降低 |
| `TankSpeed` | 50 | 坦克转向速度 |
| `Turn45Ms` / `Turn90Ms` / `Turn180Ms` | 2500 / 3000 / 4000 | 无 IMU 或偏航无效时的时间兜底 |
| `YawToleranceCenti` | 500 | 到角容差 5° |
| `CooldownMs` | 300 | 转向后直行时间（期间不检测障碍） |
| `SettleAfterTurnMs` | 300 | 转向后停车时间 |
| `UseYaw` | true | 无 IMU 时置 false，走纯时间兜底 |
| `TurnMode` | `TurnArc` | 通过性差时改 `TurnTank` |

- 扫描顺序：左 90° / 左 45° / 右 45° / 右 90°（舵机 180/135/45/0）。
- 偏航右转为正（`MPUYawSign=+1`）；方向相反改 `-1`，不要改控制符号。
- 调参时先看遥测 `dist`、`yaw` 与 `ir_mask`，确认传感器可信后再调阈值/转向。

## 舵机

| 舵机 | 通道 | 范围 | 配置 |
|---|---:|---|---|
| 前轮转向（akeman） | 0 | 1.166–1.833ms，中心约 1.5ms | `TurnServo.MinPulseNs/MaxPulseNs` |
| 超声波云台（两车） | 1 | 0.5–2.5ms | `Servo.MinPulseNs/MaxPulseNs` |

标定顺序：

1. `./ioctrl center 0` 确认前轮机械对正；不正则调齿位或整体平移脉宽范围。
2. `./ioctrl servo 0 0`、`./ioctrl servo 0 180` 检查左右极限，不顶死也不到位不足。
3. `./ioctrl pulse 0 <500..2500>` 直接写脉宽；通道 0 会被夹到 1166–1833µs。
4. 云台用 `center 1`、`servo 1 0/180` 验证扫描范围。

## 建议顺序

1. 机械与舵机中位 → 2. level 与手动手感 → 3. 循迹 PID → 4. 避障阈值与转向。

每次只改一组参数；改动前记录旧值，改动后记录日期与实车结果。
