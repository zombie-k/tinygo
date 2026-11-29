# 三套 PID 实车调参实战手册（新手向）

- 适用车型：`tt`、`akeman`、`arcade`、`follow`
- 关联文档：数学推导见 [`algorithms-and-theory.md`](algorithms-and-theory.md)，速度环自动调参脚本见 [`speed-pid-tuning.md`](speed-pid-tuning.md)，协议命令号见 [`protocol.md`](protocol.md)。

---

## 0. 30 秒建立 P / I / D 直觉

调 PID 不需要背公式，只需要记住三个字母在实车上对应的“手感”：

- **P（比例，拉回力度）**：偏多少就使多大劲往回拉。**太小** = 反应慢、拉不回；**太大** = 冲过头、车身左右画龙。
- **I（积分，治“长期偏心”）**：只要一直差一点点没对齐，就慢慢加码直到彻底对齐。专治**无编码器 TT 左右电机固有转速差**，或**闭环轮速总差一截**。
- **D（微分，刹车/阻尼）**：快回到目标时提前踩一脚刹车，**专门抑制左右甩尾与过冲**。

**黄金铁律**：无论调哪套环，永远按 **「① 先确认传感器方向符号 → ② 清零 I 和 D，只调 P 到刚不画龙 → ③ 再补 D（防甩）或 I（消静差）」** 的顺序操作，每次只改一个数。

---

## 1. 第 1 套：Auto 直行航向保持 PI（TT 车优先调这一套）

- **作用**：解决无编码器 TT 车在 Auto 巡航（`Level = 20%~30%`）时因左右电机转速差导致的直行跑偏。
- **固件静态默认值**：`firmware/app/tt/config.go` 中的 `HeadingHoldKp / HeadingHoldKi / HeadingHoldDeadbandCentiDeg / HeadingHoldMaxTurn`。
- **上位机在线热调（免重烧）**：协议命令 `Chassis.SetHeadingPI (0x08)`（权限 `PERM_TUNE`，未武装或 Link 下可用）。在 **`host/desktop/dashboard_py.py`** 拖动 `H-Kp` / `H-Ki` 滑条并点击 **`Send H-PI`** 按钮即可实时下发，满意后点 **`Export Go`** 抄回 `config.go`。

### 实车调参步骤

1. **先确认 IMU 偏航符号（只做一次）**：上电静止 2 秒校准后，在桌上顺时针右转 90°，确认 OLED 第 1 行 `Y:` 约为 **`+90`**（且第 6 行 `I:1`）。若未接 IMU（`I:0`），航向保持会自动安全关闭，不影响开环直行。
2. **先调 P（把 `H-Ki` 设为 `0`）**：
   - `H-Kp` 从 **`150`** 起步，设 `Level = 30`，在 3 米空地开 Auto 跑直线。
   - 走歪了半天才慢慢拉回 → `H-Kp` 每次 `+30`（`150 → 180 → 210`）。
   - 车身左右扭屁股（画龙）→ `H-Kp` 每次 `-30`（`180 → 150 → 120`），直到**不画龙、仅略微向一侧偏**。
3. **再加 I 消除“偏心”**：
   - 保持刚调好的 `H-Kp`，把 `H-Ki` 从 **`20`** 起步（每次 `+10`），跑 3 米直线。
   - 通常在 `20~50` 之间，1~2 秒内就能把 TT 左右电机的固有转速差彻底吃平，走出笔直直线。
4. **回写固化**：点击上位机 `Export Go`，将 `HeadingHoldKp / HeadingHoldKi` 填入 `firmware/app/tt/config.go` 重烧。

---

## 2. 第 2 套：5 路循迹 PID（Line 模式，以 P + D 为主，I 通常为 0）

- **固件静态默认值**：`firmware/app/<car>/config.go` 中的 `LineKp / LineKi / LineKd`。
- **上位机在线热调**：协议命令 `Chassis.SetPID (0x03)`（`host/desktop/app.py` 调参页、`web_server.py` 或 `host/ioctl`）。

### 实车调参步骤

1. **先验证循迹方向**：把黑线放到最左传感器 `T1` 下，OLED 的误差 `E:` 应为**负数**且车向左修正；若方向反了，切换 `config.go` 的 `LineOrder`（不要把 `LineKp` 改成负数）。
2. **固定 `LineKi = 0, LineKd = 0`，低速（`Level = 20~30`）调 `LineKp`**：
   - 从 **`200`** 起步跑直道+缓弯。
   - 过弯冲出黑线、转不过来 → 每次 `+50`（常见区间 `250~450`）。
   - 在直线上明显左右晃 → 略微减小 `LineKp`。
3. **再加 `LineKd` 抑制摆动**：
   - 保持 `LineKp`，把 `LineKd` 从 **`300`** 往上加（经验区间 `LineKd ≈ 1.5~3 × LineKp`，如 `Kp=300, Kd=600~800`）。
   - 入弯干脆、出弯不甩尾即达标；若车头高频细抖，把 `LineKd` 往回减 `100~200`。

---

## 3. 第 3 套：编码器闭环速度环 PID（仅 `akeman` / `arcade` / `follow`）

> TT 车无编码器，无需调此环（`Speed.Enabled = false`）。

### 推荐方式：上位机一键自动整定（免手猜）

1. **架空车轮离地**，手推两轮向前转，确认上位机 `L / R` 轮速均为**正数**（哪边为负就把 `config.go` 对应的 `EncoderSignL/R` 改为 `-1`）。
2. 连上串口后，在 **`host/desktop/dashboard_py.py`** 点击 **`Auto-Tune`** 按钮，或命令行执行：
   ```bash
   python3 host/desktop/autotune.py --port /dev/ttyUSB0 --baud 115200
   ```
3. 工具会自动完成开环阶跃（测 `MaxPulsesL/R` + FOPDT 模型）→ IMC 理论初值 → 闭环坐标下降寻优，并输出可直接粘贴到 `firmware/app/<car>/config.go` 的 `SpeedConfig` 代码块。

---

## 4. 现场按现象速查表

| 看到的实车现象 | 根本原因 | 怎么改 |
|----------------|----------|--------|
| 车左右大幅画龙、来回扭 | **P 太大** | `Kp` 减小 20%~30% |
| 响应软绵绵、转弯/纠偏慢半拍 | **P 太小** | `Kp` 增大 20%~30% |
| 走得很稳但一直偏向一侧 / 速度总差一截 | **缺少 I（静差）** | 缓慢增大 `Ki`（每次 `+10~20`） |
| 弯道切回直线时来回甩几下才稳 | **D 不够** | 增大 `Kd`（循迹环） |
| 车头或轮子高频细碎抖动、嗡嗡响 | **D 太大**或死区太小 | 减小 `Kd`，或加大 `Deadband` |
| 一启动就疯狂往反方向打转 | **传感器符号反了** | 先改 `YawSign` / `LineOrder` / `EncoderSign`，不要调 PID |
