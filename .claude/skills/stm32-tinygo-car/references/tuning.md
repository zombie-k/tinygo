# 调参速查

完整内容见 `docs/implementation.md` §11 与 `docs/requirements.md` §9。
**所有默认值均未实车验证**；每次只改一项，结果记录到
`docs/verification.md`；不得通过改控制符号“修方向”。

## 参数位置

- 车型参数：`firmware/akeman/config.go`、`firmware/arcade/config.go` 的
  `var cfg = control.Config{...}`；周期/通道常量在同文件底部。
- 运行时主机可改 PID/level/舵机位置，仅 `!Armed || Link` 时接受；
  不写 Flash，重启回默认值。`SetPID` 每个增益必须 `0..10000`（×1000），
  越界返回 `BAD_PARAM`，不做夹紧。

## PID（Tracker，增益 ×1000）

| 参数 | AkeMan | Arcade | 调法 |
|------|------:|------:|------|
| `TrackerKp` | 300 | 300 | 先调 Kp，能跟弯且不明显左右摆；过大振荡 |
| `TrackerKi` | 0 | 0 | 一般保持 0；有恒定偏置再加 |
| `TrackerKd` | 800 | 0 | 抑制过冲；噪声大时降低或保持 0 |
| `TrackerMaxIntegral` | 100000 | 100000 | 抗饱和；Ki=0 时无效果 |
| `TrackerLostLineMs` | 200 | 200 | 丢线搜索窗；超过则停车（默认策略） |
| `LostLinePolicy` | SearchThenStop | SearchThenStop | 可选 Continue/Stop |
| `LineOrder` | Tracking1Leftmost | Tracking1Leftmost | **先标定，再调 PID** |

`turn = clamp(PID(err)/1000, ±maxTurn)`，`maxTurn=clamp(level*2,30,100)`；
转向不足先查 level 与机械转向，不要盲目加 Kp。

## LineOrder 标定

1. 把线放在 Tracking1 正下方。
2. 看 OLED 行 4（0 起，物理第 5 行）：AkeMan 标签 `E:`、Arcade 标签
   `Trk:`，读数应为负（线在左），车应向左修正。
3. 若符号相反或车向右修正，改 `LineOrder` 为 `LineTracking1Rightmost`。
4. 不要改 PID 的 Kp/Kd 符号；那会破坏丢线搜索方向。

## 转向中位 trim（AkeMan）

- `Servo.MinPulseNs/MidPulseNs/MaxPulseNs = 1_166_666 / 1_500_000 /
  1_833_333 ns`，`TrimNs=50_000`（+50µs），实际中位 **1.55ms**。
- disarm 下 `turn=0` 或主机 `servo 0 90`，前轮应正前；偏左/偏右以
  10–20µs 步长改 `TrimNs`。
- `Min/MaxPulseNs` 是机械端点，不要为多打方向去改；先装正舵机臂/连杆。
- 主机 `Steering.SetPulse` 单位是 **µs**；`TrimNs`/`TurnPulseNs` 是 **ns**。

## YawSign（AkeMan Auto）

- 默认 `YawSign=1`；只在 `avoidTurnDone` 应用一次，MPU 驱动不重复取反。
- 手动右转看 yaw：增大 → `YawSign=1`；减小 → `YawSign=-1`；不想用 yaw
  结束 → `0`（只用 2.5/3/4s 超时）。
- 符号错时 Auto 每次转向都比目标大（直到超时）；先修 `YawSign`。

## 阈值与避障（AkeMan）

| 参数 | 默认 | 影响 |
|------|-----:|------|
| `ObstacleDistThresholdMM` | 350 | 触发/全阻塞判定；遥测 obstacle |
| `SonarValidWindowMs` | 150 | 最近有效距离保鲜期（3×50ms） |
| `ScanSettleMs` | 250 | 每角等待；太小舵机未到位 |
| `AvoidCooldownMs` | 300 | 防重复触发 |
| `AvoidPrefer45HysteresisMM` | 100 | 45° 优先容差 |
| `TankTurnSpeedPct` | 50 | Tank 转向轮速 |
| `ArcTurnThrottlePct` | 60 | Arc 转向油门 |
| `Turn45/90/180TimeoutMs` | 2500/3000/4000 | 无 IMU/yaw 不达标兜底 |
| `TurnToleranceCentiDeg` | 500 | yaw 容差 5° |
| `AvoidTurnMode` | Tank | 可选 Arc |

扫描角固定 `[180,135,45,0]`（左 90/左 45/右 45/右 90），中心 90°；一次
完整扫描约 1.1–1.2s（100ms 停车 + 4×(设置+250ms settle+采样)）。若角度与
车头不符，先检查声呐舵机安装/连杆。

## 编码器速度环（默认开启）

| 参数 | 默认 | 说明 |
|------|-----:|------|
| `Speed.Enabled` | true | 闭环；false 时目标直通 PWM |
| `MaxPulsesL/R` | 370 | **必须实测**：满速直行 50ms 脉冲数；两轮分开 |
| `EncoderSignL/R` | 1 | 前进计数递增为 1，递减为 -1 |
| `MinPWM` | 5 | 死区补偿（%） |
| `Kp/Ki/Kd` | 500/800/0 | 增量 PID，×1000 |
| `SlewLimit` | 30 | 每 50ms PWM 最大变化（%） |
| `StallPWM` | 60 | 触发堵转的 PWM 下限 |
| `StallCycles` | 20 | 连续 1s 无脉冲判堵转，撤销武装并锁存 `FailsafeStall` |

调法：先 `closedloop 0` 标定方向与死区，再实测 `maxpulses`；闭环后先加
`Kp` 到轻微振荡再回退，`Ki` 消除静差，`Kd` 一般保持 0。每次改参数后重做
A7–A9（旧称 HW-13..HW-16）。第一次闭环必须架起车轮或保持 `closedloop 0`。

## Manual / 通用

| 参数 | 默认 | 说明 |
|------|-----:|------|
| `IRThrottleLimit` | 30 | 前向 IR 触发时限油门；只限前进 |
| `SteeringGainPct` | 100 | 手动转向增益；不乘 level |
| `MaxLevel` | 90 | level 硬上限 |
| `StopOnLinkLoss` | true | PS2 失联是否 disarm |
| `LinkTimeoutMs` | 500 | Link 无驱动超时；配置 ≤0 仍回退 500ms，不会关闭 |

调参后重新构建该车并检查 `-size short`；最终实测 AkeMan 37,368B、Arcade
33,864B（预算 63,000B，余量分别 25,632B/29,136B；bss 均 4,316B，另计
OLED 堆约 2.1KB），新增参数/字符串前仍先评估。
