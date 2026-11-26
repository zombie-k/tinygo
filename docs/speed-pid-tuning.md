# 速度环 PID 调参指南

闭环在 `firmware/control/speed.go`：每 **50ms** 用编码器脉冲做前馈 + **增量式 PID**，
再限幅 / 斜率 / 死区 / 堵转。增益约定 **×1000**（`Kp=500` ≈ 0.5）。

自动化例程：`firmware/examples/speed_pid_tune`（架起车轮烧录即可）。

## 1. 先搞清楚控制量

| 量 | 含义 | 哪里看 |
|----|------|--------|
| `target` | 轮速目标 %，[-100,100] | 例程设定 / 整车 `DriveFrame.Left/Right` |
| `setpoint` | `target × MaxPulses / 100`（本周期期望脉冲） | 由 MaxPulses 标定决定 |
| `actual` | `raw × EncoderSign`（本周期实测脉冲） | UART `dL/dR`、遥测 |
| `e` | `setpoint - actual` | 静差/振荡的核心 |
| `PWM` | 前馈 `target` + `Δu/1000` 再过斜率/死区 | UART `pwmL/R`、听噪声/看电流 |
| `Kp/Ki/Kd` | 增量式系数 ×1000 | `config.go` 的 `Speed` |

关注优先级：**方向对 → MaxPulses 准 → 不振 → 静差小 → 起步不猛**。

## 2. 调参顺序（必须按序）

### ① EncoderSign（方向）

手推车身**前进**：左右 `dL/dR` 应为正。某侧为负 → 该侧 `EncoderSign=-1`。  
错了会正反馈（飞车或立刻堵转锁存）。

### ② MaxPulsesL/R（量程）

架起车轮，开环 **PWM=100** 直行，读稳定后的 **50ms 脉冲绝对值**（左右分开填）。  
偏大 → 同样 target 实际偏慢；偏小 → 偏快且易过冲/误判堵转。

### ③ MinPWM（死区）

从小 PWM 往上扫，记下**刚好能转**的最小值。太小闭环以为“没转”猛加；太大低速发硬。

### ④ Kp（比例 / 阻尼）

`Ki=Kd=0`，阶跃到中等目标（如 50%）：

- 太小：慢、跟不住  
- 合适：较快到位，轻微一次过冲可接受  
- 太大：左右抖、`e` 频繁变号、PWM 来回抽

经验：先找到刚开始抖的 `Kp`，再乘约 **0.4～0.6** 作为工作点。

### ⑤ Ki（消静差）

固定上一步 Kp，阶跃后看稳态 `|e|`：

- 太小：到位后长期偏一点  
- 合适：1～2s 内误差收进几个脉冲  
- 太大：低频晃、积分把轮子顶满

本栈默认 `Kd=0`；车轮惯性大时先别开 Kd。

### ⑥ SlewLimit / 堵转

`SlewLimit` 限每 50ms PWM 变化（默认 30）——调 Kp 时可暂时放大以免盖住动态。  
`StallPWM/StallCycles`：架起能跑、捏死轮应锁存；误锁则加大周期或阈值。

## 3. 自动化例程做什么

`speed_pid_tune` 按上面顺序自动跑，并在 UART 打分：

1. 开环测 `EncoderSign`  
2. 开环满速测 `MaxPulsesL/R`  
3. 扫描 `MinPWM`  
4. **Kp 扫描**（Ki=Kd=0）：阶跃 50%，算 IAE、过冲、误差过零次数 → 选分最低  
5. **Ki 扫描**（固定最佳 Kp）  
6. 打印可粘贴进 `akeman/arcade/config.go` 的 `Speed: control.SpeedConfig{...}`

OLED 显示当前阶段与候选增益；详细看串口 `CSV` 行。

## 4. 串口该盯哪些数

```
CSV stage=kp kp=500 ki=0 iae=1200 zc=2 over=40 steady=8 score=1380
```

| 字段 | 好的样子 | 坏的样子 |
|------|----------|----------|
| `iae` | 相对同组更小 | 很大 → 跟不住或狂振 |
| `zc` | 0～2 | ≥4～6 → 振荡，Kp/Ki 过大 |
| `over` | 小 | 远超 setpoint → 过冲 |
| `steady` | 接近 0～几个脉冲 | 长期很大 → Ki 不够或 MaxPulses 错 |
| `LOCK` | 不应出现（架起） | 出现 → 编码器/Sign/机械 |

## 5. 结果怎么用

把例程结尾打印的块复制到：

- `firmware/app/akeman/config.go` → `Speed: control.SpeedConfig{...}`
- `firmware/app/arcade/config.go` 同理（左右 MaxPulses 可能不同）

地面实车再验：换电池、地毯/瓷砖、载重后可能要略收 Kp 或加 MinPWM。  
未标定前可用主机 `closedloop 0` 开环，勿声称“速度已调好”。

## 6. 安全

- **必须架起车轮**；例程会跑满速开环与多次阶跃。  
- 需 TinyGo TIM1 节拍补丁（电机 TIM4），见 `scripts/patch-tinygo-f103-tick.sh`。  
- 自动结果是**起点**，不是最终验收；验收回填 `verification.md`。
