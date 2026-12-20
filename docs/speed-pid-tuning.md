# PID 实车调参总指南（航向 / 循迹 / 速度环）

- **适用车型**：`akeman`、`arcade/enc`、`arcade/tt`、`follow`
- **关联文档**：数学推导见 [`algorithms-and-theory.md`](algorithms-and-theory.md)，协议命令号见 [`protocol.md`](protocol.md)，验收回填见 [`verification.md`](verification.md)。

---

## 0. 30 秒建立 P / I / D 直觉

- **P（比例，拉回力度）**：偏多少就使多大劲往回拉。太小 = 反应慢；太大 = 冲过头、车身左右画龙。
- **I（积分，治“长期偏心”）**：只要一直差一点没对齐，就慢慢加码直到对齐。专治**无编码器 TT 左右电机固有转速差**，或**闭环轮速静差**。
- **D（微分，刹车/阻尼）**：快回到目标时提前刹车，**专门抑制左右甩尾与过冲**。

**黄金铁律**：无论调哪套环，永远按 **「① 先确认传感器方向符号 → ② 清零 I/D，只调 P 到刚不画龙 → ③ 再补 D（防甩）或 I（消静差）」** 顺序，每次只改一个数。

---

## 1. 第 1 套：Auto 直行航向保持 PI/PID（`arcade/tt` 优先）

- **作用**：解决无编码器 TT 车在 Auto 巡航时因左右电机固有转速差导致的直行跑偏。
- **固件静态默认值（`firmware/app/arcade/tt/config.go`）**：`HeadingHoldKp: 85`、`HeadingHoldKi: 15`、`HeadingHoldKd: 90`（角速度阻尼，抑制甩尾）、`HeadingHoldDeadbandCentiDeg: 150`（1.5°）、`HeadingHoldMaxTurn: 15`。
- **上位机在线热调（免重烧）**：协议命令 `Chassis.SetHeadingPI (0x08)`（`PERM_TUNE`，未武装或 Offboard 下可用），可在原生 Qt 地面站 `host/desktop/main.py`（`dashboard_qt.py` Tab 4 参数与调优页）或 `host/ioctl` 实时下发。

### 实车步骤
1. **先确认 IMU 偏航符号（只做一次）**：上电静止 2s 校准后，顺时针右转 90°，确认 OLED 第 1 行 `Y:` 约为 `+90` 且 `I:1`（未接 IMU 时航向保持自动关闭）。
2. **先调 P（设 `H-Ki = 0`）**：`Level = 30` 在 3 米空地跑直线；走歪拉回慢则每次 `+20~30`，左右画龙则每次 `-20~30`，直到不画龙、仅略偏一侧。
3. **再加 I 消“偏心”**：从 `15~20` 起步（每次 `+5~10`），1–2s 内吃平左右轮固有转速差；若仍有回正甩尾，可在 `config.go` 增大 `HeadingHoldKd` 阻尼。
4. **回写固化**：将最终值回填 `firmware/app/arcade/tt/config.go` 重烧。

---

## 2. 第 2 套：5 路循迹 PD（`AutoLine` 模式，通常 `Ki = 0`）

- **固件静态默认值**：`akeman`/`arcade/tt` 为 `LineKp: 300, LineKi: 0, LineKd: 800`；`arcade/enc` 为 `LineKp: 300, LineKi: 0, LineKd: 0`（`follow` 无循迹传感器，未置 `CAP_LINE`）。
- **上位机在线热调**：协议命令 `Chassis.SetPID (0x03)`，通过 `host/desktop/main.py`（`dashboard_qt.py` Tab 4）或 `host/ioctl pid <kp> <ki> <kd>` 下发。

### 实车步骤
1. **先验证循迹方向**：黑线放最左传感器 `T1` 下，OLED 误差 `E:` 应为负数且车向左修正；若方向相反，改 `config.go` 的 `LineOrder`，不要把 `LineKp` 改为负数。
2. **固定 `LineKi = 0, LineKd = 0`，低速（`Level = 20~30`）调 `LineKp`**：从 `200` 起步，转不过弯每次 `+50`（常见 `250~450`），直道晃动则减小。
3. **再加 `LineKd` 抑制摆动**：从 `300` 起步（经验区间 `LineKd ≈ 1.5~3 × LineKp`）；若车头高频细抖则回减 `100~200`。

---

## 3. 第 3 套：编码器闭环速度环 PID（仅 `akeman` / `arcade/enc` / `follow`）

> `arcade/tt` 无编码器（`Speed.Enabled = false`，DCE 裁剪），无需调此环。

闭环在 `firmware/control/speed.go`：每 **50ms** 用编码器脉冲做**前馈 + 位置式 P/D + 条件积分抗饱和**（带 `corr` 累加器与输出抗饱和限幅），再经斜坡限幅 / 死区补偿 / 堵转保护。增益约定 **×1000**（`Kp=180` 表示 $0.180$）。当前生产默认：`akeman` `180/50/0`（`MaxPulses 422/418`），`arcade`/`follow` `150/50/0`（`MaxPulses 370/370`）。

| 方案 | 入口 | 优点 | 适用场景 |
|------|------|------|----------|
| **方案 A（推荐）：上位机在线自动整定** | `host/desktop/autotune.py` 或 `host/desktop/main.py`（Tab 4） | **无需重烧固件**，复用 `pkg/protocol` 自动完成 FOPDT 辨识 → IMC 初值 → 闭环坐标寻优，支持 `--simulate` 离线预演 | 生产固件已烧录、日常换电池/换地面/实车微调 |
| **方案 B：板端独立扫描例程** | `firmware/examples/speed_pid_tune` | 不依赖上位机，直接测 `EncoderSign`/`MinPWM`/`MaxPulses` 并扫 `Kp`/`Ki` | 首次装机摸底、无上位机联调环境 |

### 3.1 方案 A：上位机在线联动自动调参

`host/desktop/autotune.py` 复用 `SetMode(Offboard)` → `SetReady(1)` → `SetClosedLoop` → `SetMaxPulses` → `SetSpeedPID` → `SetWheel` + 100ms 遥测 `speed_l`/`speed_r`（UDP 经树莓派连接时自动下发 `OP_SET_OWNER: pc`）：

1. **安全握手**：进入 Offboard 并武装，确认遥测有效且无 `FAILSAFE`。
2. **Stage 1 — 开环阶跃辨识（FOPDT）**：关闭闭环，下发 `0 → 60%` 阶跃，校验 `EncoderSign`、外推满速 50ms 基准 `MaxPulsesL/R`、Smith 两点法辨识 $G(s)=\frac{K}{\tau s+1}e^{-\theta s}$。
3. **Stage 2 — IMC 理论初值综合**：计算无振荡的保守 `(Kp, Ki, Kd=0)`（换算为 `×1000`）。
4. **Stage 3 — 闭环验证与坐标寻优**：50% 目标阶跃采集 $t_r$、$M_p\%$、$t_s$、$e_{ss}\%$、$N_{\text{zc}}$ 与 ITAE，沿 $(K_p, K_i)$ 寻优。
5. **自动安全停机与配置输出**：退出前（含 `Ctrl+C`）一律下发 `SetWheel(0,0)` + `System.Stop`，打印可粘贴的 `control.SpeedConfig{...}` 与 JSON 报告。

```bash
# 1) 无需硬件：离线一阶电机模型预演
python3 host/desktop/autotune.py --simulate
# 2) 连接真实小车（必须先架起车轮！支持 serial:// 或 udp://<pi-ip>:9000）
python3 host/desktop/autotune.py --port /dev/rfcomm0 --baud 115200 --report /tmp/pid_report.json
```

### 3.2 方案 B：板端独立扫描例程

```bash
./scripts/flash.sh ./firmware/examples/speed_pid_tune
python3 -m serial.tools.miniterm /dev/ttyUSB0 115200
```

按顺序自动执行 `EncoderSign → MaxPulsesL/R → MinPWM → Kp 扫描 → Ki 扫描 → 验证阶跃`（若极性已知可先改示例顶部 `motorCalib`），串口输出 `CSV stage=kp kp=... ki=... iae=... zc=... over=... steady=... score=...`：`iae` 越小越好、`zc` 控在 `0–2`（`≥4` 表示振荡）、`steady` 趋近 `0`、架空不应出现 `LOCK`。

### 3.3 速度环控制量复核要点

| 量 | 含义 | 关注标准 |
|----|------|----------|
| `EncoderSign` | 编码器方向（前进为正） | 错则正反馈飞车或立刻堵转锁存 |
| `MaxPulsesL/R` | 满速 50ms 脉冲数 | 必须左右分开实测；偏小易过冲/误锁 |
| `MinPWM` | 静摩擦死区最小占空比 | 刚好能连续转动，默认 `5%` |
| `Kp` | 增量比例项（×1000） | 实测 `100–250` 最稳；`≥500` 环路增益过高易离散振荡 |
| `Ki` | 增量积分项（×1000） | 消除稳态静差且无低频晃动（典型 `30–100`） |
| `Kd` | 二阶差分项（×1000） | 编码器量化噪声大，默认保持 `0` |
| `SlewLimit` | 每 50ms 最大 PWM 步长 | `akeman` 25% / `arcade`/`follow` 30%，抑制起步浪涌 |

关注优先级：**方向对 → MaxPulses 准 → 不振 → 静差小 → 起步不猛**。将输出回填 `firmware/app/{akeman,arcade/enc,follow}/config.go`；**首次必须架起车轮**，落地后若轻微过冲可将 `Kp`/`Ki` 下调 `15%–25%`。

---

## 4. 现场按现象速查表

| 看到的实车现象 | 根本原因 | 怎么改 |
|----------------|----------|--------|
| 车左右大幅画龙、来回扭 | **P 太大** | `Kp` 减小 20%–30% |
| 响应软绵绵、转弯/纠偏慢半拍 | **P 太小** | `Kp` 增大 20%–30% |
| 走得很稳但一直偏向一侧 / 速度总差一截 | **缺少 I（静差）** | 缓慢增大 `Ki`（每次 `+10~20`） |
| 弯道切回直线时来回甩几下才稳 | **D 不够** | 增大 `Kd`（循迹/航向环） |
| 车头或轮子高频细碎抖动、嗡嗡响 | **D 太大**或死区太小 | 减小 `Kd`，或加大 `Deadband` |
| 一启动就疯狂往反方向打转 / 立刻堵转 | **传感器符号反了** | 先改 `YawSign` / `LineOrder` / `EncoderSign`，不要调 PID |
