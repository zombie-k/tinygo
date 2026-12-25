# 控制理论、运动学、本地闭环机动与视觉级联跟随

> 本文档是全栈控制算法与数学模型的唯一真相源，覆盖 `firmware/control/*`（100 Hz 裸机实时控制核）与 `vision/follow/*`（二维云台-底盘级联视觉跟踪）。具体实车标定值见 [hardware.md](hardware.md)，通信载荷见 [protocol.md](protocol.md)。

## 1. 坐标系与物理量纲统一约定

| 量 | 符号 / 字段 | 物理单位 | 正负方向（全栈唯一约定） |
| :--- | :--- | :---: | :--- |
| 车体偏航与定角目标 | `YawCentiDeg` / `delta_cdeg` | `0.01°` (`cdeg`) | **右手系：CCW 逆时针左转为正 (`+`)，CW 顺时针右转为负 (`-`)** |
| 底盘油门与转向指令 | `Throttle` / `Turn` | `%` (`[-100, +100]`) | `Throttle > 0` 前进；`Turn > 0` 右转 CW（`L = t + u, R = t - u`） |
| 云台水平角 | `GimbalYawDeg` | `°` (`[10°, 170°]`) | 中位 `90°`；`> 90°` 向右看，`< 90°` 向左看（硬件 `Invert=true` 已屏蔽） |
| 云台俯仰角 | `GimbalPitchDeg` | `°` (`[15°, 175°]`) | AkeMan 水平中位 `75°` / Arcade `80°`；越小越抬头、越大越低头 |
| 舵机脉宽 | `pulseUs` | `µs` (`[500, 2500]`) | 唯一换算公式在 `firmware/driver/servo/math.go` |

## 2. 安全优先级金字塔（`firmware/control/safety.go`）

任意控制拍的最终执行器输出均须穿过唯一门控 `ApplySafety`：

> **`FAILSAFE`（锁存） > `READY / ARMED` > `DISARMED`**

- **触发故障锁存（`Failsafe = true`）的条件**：收到 `System.Stop`/`Chassis.Stop` 或手柄 `SELECT`（`FAILSAFE_DISARMED`）；`MODE_OFFBOARD` 超过 `500 ms` 未收到有效驱动或机动期心跳（`FAILSAFE_LINK_LOST`，同时退回 `MODE_RC`）；RC/自动模式 PS2 连续 3 拍失联（`FAILSAFE_PS2_LOST`）；速度闭环连续 20 拍（1.0 s）输出 `≥ 60%` 且实测转速 `< 10%`（`FAILSAFE_STALL`）。
- **Offboard 前向防撞迟滞**：启用 `OffboardObstacleGate` 时，前向 `IR` 或超声 `< 350 mm` 立即截断正油门，直到距离回升超过 `380 mm`（`+30 mm` 迟滞）且双侧红外释放后才恢复前进。

## 3. 底盘运动学混控（`firmware/control/kinematics.go`）

### 3.1 差速混控（`ArcadeMix`）

设油门 `t ∈ [-100, 100]`与转向 `u ∈ [-100, 100]`（右转为正）：

$$
L = t + u,\quad R = t - u
$$

若 `max(|L|, |R|) > 100`，则按`100 / max(|L|, |R|)`等比缩放，保持曲率不变。

### 3.2 阿克曼几何内轮比混控（`AckermannMix`，`CAP_STEER_SERVO=1`）

根据实车 `±30°` 前轮转角与轮距/轴距几何关系，定义满舵内轮最大降速系数 `k = 0.45` （满舵时内轮保持 `55%` 线速度，避免内轮静止拖胎卡滞）：

$$
\begin{cases}
L = t,\quad R = t \cdot \left(1 - 0.45\,\dfrac{u}{100}\right), & (u > 0,\ \text{右转}) \\[6pt]
L = t \cdot \left(1 + 0.45\,\dfrac{u}{100}\right),\quad R = t, & (u < 0,\ \text{左转})
\end{cases}
$$

前轮转向指令 `Steering = Clamp100(u)` 经 `servo.TurnPulseUs` 线性映射至 `ch0` 端点脉宽 `[1167, 1833] µs`（中位 `1550 µs`）。在 `arcade` 固件中 `CAP_STEER_SERVO = 0`，LLVM 常量折叠将 `AckermannMix` 与 `TurnPulseUs` 完全消除。

## 4. 归一化千分比速度闭环（`firmware/control/speed.go`）

速度环固定每 `50 ms`（`SpeedTick`）运行一次，全程纯 `int32` 运算（零 `int64` 软除、零堆分配）：

1. **千分比 `‰` 误差归一化**（与电机减速比/编码器线数 `MaxPulses` 解耦）：

   $$
   e_{\mathrm{pm}} = \mathrm{clamp}\!\left(10 \cdot \mathrm{target} - \frac{1000 \cdot \mathrm{actual}_{\mathrm{pulses}}}{\mathrm{MaxPulses}},\; -2000,\; 2000\right)
   $$

2. **前馈 + 位置式 PID + 条件积分抗饱和**（增益标度 `×1000`，`Kp = 1000` 即 `1.0% PWM / 1% 速度误差`）：

   $$
   u_{\mathrm{milli}} = 1000 \cdot \mathrm{target} + \frac{K_p e_{\mathrm{pm}}}{10} + I_{\mathrm{cond}} + \frac{K_d (e_{\mathrm{pm}} - e_{\mathrm{pm},k-1})}{10}
   $$

   当试探输出已顶至有效斜坡/饱和/防反接边界且积分增量继续同向推挤时冻结积分。

3. **禁反接制动（Anti-Plugging）与斜坡/死区**：正目标超速时输出下限夹紧至 `0`（滑行而非反转拉垮电源）；每 `50 ms` 变化幅度受 `SlewLimit` 限制（开环与闭环共用同一 50 ms 节拍）；非零输出低于 `MinPWM`（`5%`）时抬升至 `MinPWM` 克服静摩擦。
4. **方向敏感堵转保护**：仅在输出达到 `StallPWM`（`60%`）且同向实际速度低于 `100 ‰`（`10%`）连续 `StallCycles = 20` 拍时锁存堵转故障。

> 上位机 `host/desktop/autotune.py` 利用 Protocol v2 遥测中的固件本地单调时间戳 `UptimeMs16` 对阶跃响应做 FOPDT 辨识，提取参数 `(K, τ, θ)` ，再用 IMC 规则综合出与上述千分比量纲同构的 `(K_p, K_i)` 并做闭环寻优。

## 5. IMU 航向保持 PID（`firmware/control/heading.go`）

供 `AutoAvoid` 巡航与 `DriveDistance` 共用：
- 经 `yawSign` 归一化后的偏航角  `ψ_CCW` 以左转为正；误差`e_CCW = ψ_CCW - ψ_target` 落入 `±DeadbandCentiDeg`（默认 `±1.5°`）时置零。
- 微分项采用 **测量微分（Derivative on Measurement）**：以时间常数`τ = 40 ms`低通滤波后的角速度`dψ_CCW/dt` 产生阻尼，避免目标切换冲击；当向左甩头且 `dψ_CCW/dt > 0` 时叠加正 `turn`（向右）提前刹停。
- 积分项在总输出顶至 `±MaxTurn` 时冻结抗饱和。

## 6. STM32 100 Hz 本地闭环机动原语（`firmware/control/maneuver.go`）

### 6.1 定角原地旋转（`CMD_CHASSIS_TURN_ANGLE` / `TurnLoopState`）

- **AkeMan 自动切策略**：进入 `TurnAngle` 时自动保存 `Steer`、回正前轮（`Steering = 0`）并临时切为 `STEER_ARCADE` 差速原地旋转；无论完成、超时、急停、堵转、断连还是切模式，均调用 `restoreSteer` 无条件恢复原策略。
- **梯形比例 + 角速度阻尼减速律**：
  - 剩余误差 $r = \Delta\psi_{\mathrm{target}} - \Delta\psi_{\mathrm{CCW}}$ ；距离目标 `≥ 30°` 时以 `MaxSpeedPct` 恒速旋转，进入 `30°` 减速带后线性降至最低有效转速 `TURN_MIN_SPEED_PCT = 18%`；
  - 叠加经 $\tau = 30\ \mathrm{ms}$ 低通滤波后的角速度阻尼 $d_{\mathrm{cmd}} = \dot{\psi}_{\mathrm{CCW}} \cdot K_d / 10000$ ，高速临近且阻尼要求反向刹停时切换为短路制动 `Brake()`；
  - 进入 `±1.50°` 容差带且角速度 `≤ 25°/s` 后施加 `Brake()` 稳态确认 `100 ms` 才置位 `MANEUVER_DONE`。
- **断连安全**：完整闭环跑在 STM32 100 Hz 主循环（延迟 `20 ms` 对应 `50 Hz` MPU 采样），上位机随时断连也能精确刹停在目标角，彻底消除链路超时盲转过冲。

### 6.2 定距直行（`CMD_CHASSIS_DRIVE_DIST`）

- 累计 `50 ms` 方向修正后的双轮平均脉冲（内部以 `TraveledPulses2` 累计 $\sum (\mathrm{dL} + \mathrm{dR})$ 避免奇偶截断漂移）。
- 前向行驶强制串联前向 IR + `350 mm` 超声急停门控；接近目标进入 `decelBand = max(200, 2 × avgMax)` 梯形减速至 `16%`，到达容差后短路制动 `100 ms` 确认；可选启用 `HeadingHold`（阿克曼倒车时自动反相转向符号）。

## 7. 自动避障 FSM 与声呐静音窗对齐（`firmware/control/avoid.go`）

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> STOPPING: IR 触发 或 Sonar 小于 350mm
  STOPPING --> SCAN_SET: 刹车 100ms
  SCAN_SET --> SCAN_SETTLE: 依次转至 180° / 135° / 45° / 0°
  SCAN_SETTLE --> SCAN_SAMPLE: 等待 max(ScanSettleMs, muteMs + 3×60ms)
  SCAN_SAMPLE --> SCAN_SET: 未扫完 4 扇区
  SCAN_SAMPLE --> CHOOSE: 4 扇区采满
  CHOOSE --> TURN: 融合 IR + 45° 滞回选路 (复用 TurnLoopState)
  TURN --> COOLDOWN: 到角/超时 (120ms 短路制动)
  COOLDOWN --> IDLE: 冷却 300ms
```

- **静音窗对齐公式**：声呐舵机跨角 $\Delta\theta$ 移动时，`runtime` 屏蔽回波时长为 $t_{\mathrm{mute}} = \min(\mathrm{MaxMute},\; 20 + 2|\Delta\theta|)\ \mathrm{ms}$ （`90°` 跳变为 `200 ms`）。避障等待时间取 $\max(\mathrm{ScanSettleMs},\; t_{\mathrm{mute}} + 3 \times 60\ \mathrm{ms}) = 380\ \mathrm{ms}$ ，确保静音结束后必定采满 3 点中值滤波样本。

## 8. 视觉针孔/关键点测距与云台-底盘级联跟随（`vision/follow/`）

### 8.1 关键点瞄准与双估距融合（`geometry.go`）
- **瞄准点 `aimPoint`**：5 点人脸优先瞄准双眼与鼻尖中心；17 点 COCO 骨架优先瞄准双肩/上躯干中心；并叠加到滤波框中心保留平滑性。
- **双估距融合**：结合针孔成像（基于目标身高/人脸高与垂直视场角 `VFOVDeg`）与云台俯仰角几何高度差估距；当两者相对偏差超过 `DisagreeRatio = 0.40` 或仰角小于 `MinPitchDeg = 5°` 时自动降级取稳健分支。

### 8.2 三级连续时间抗抖（`filter.go`）
1. **One-Euro 自适应低通滤波**：静止时强平滑（`MinCutoff = 1.2 Hz`），快速运动时由速度项 `Beta = 5.0` 自动放宽带宽降低相位滞后；
2. **单一施密特迟滞死区**：通过 `Params.EffectiveDeadzone()` 统一控制与 HUD 死区半径，进区阈值 `< hDZ * 0.5`、出区阈值 `> hDZ`，彻底消除边界反复启停；
3. **零旁路非对称油门斜坡**：加速上限 `65 %/s`，减速上限 `120 %/s`（快收慢起）。

### 8.3 C1 树莓派传感融合与云台-底盘级联（`safety.go` / `tracker.go` / `scan.go`）
- **三模式控制律**：`chassis`（仅底盘）、`gimbal`（仅 2D 云台内环 PD）、`cascade`（云台内环高速锁靶 + 底盘外环追踪云台偏航误差 $\theta_{\mathrm{yaw}} - 90^\circ$ ，偏航超 `55°` 时进入原地快转）。
- **C1 传感融合防撞**：前向声呐 `< 900 mm` 线性减速、`< 500 mm` 软刹阻断、回升至 `> 660 mm` 滞回释放；丢回波保持 `500 ms`；IR 遮挡带 `400 ms` 释放防抖。进入短时遮挡 `HOLD` 状态时仍保留 `sonarScale` 减速，并在阿克曼模式下守住 `MinMoveThrottle`（18%）地板防止死区挂停。
- **表驱动主动扫描**：丢失目标先短时 `HOLD`（`500 ms`）→ `REACQUIRE`（`2500 ms`）→ `SCAN` 双层俯仰（高仰角相对 `ForwardPitch=75°` 抬头 `10°`）左右往返扫描。

## 9. 配套交互式原理动画

本文档覆盖的三组核心控制律均提供可实时调参、可注入故障的单文件 HTML5 交互沙盘（总索引见 [animations/README.md](animations/README.md)）：

- 阿克曼几何内轮比（`k=0.45`）、归一化 `‰` 速度闭环与 STM32 100 Hz `CMD_CHASSIS_TURN_ANGLE` 对比旧 PC 端滞后震荡：[02-kinematics-speed-maneuver.html](animations/02-kinematics-speed-maneuver.html)
- 安全优先级金字塔（`FAILSAFE > READY > DISARMED`）、350 mm / 380 mm 迟滞防撞墙与自动避障 4 扇区静音采样雷达：[03-safety-mode-fsm.html](animations/03-safety-mode-fsm.html)
- 2D 俯视 + FPV 双视图视觉级联跟踪（针孔/关键点测距、One-Euro + 单施密特迟滞、AkeMan 平视 `75°`、C1 融合与 `HOLD -> REACQUIRE -> SCAN`）：[05-vision-cascade-tracker.html](animations/05-vision-cascade-tracker.html)
