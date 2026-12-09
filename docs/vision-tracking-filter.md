# 视觉跟踪三层防抖滤波与连续时间控制原理

本文档详细解析 [`vision/follow/filter.go`](../vision/follow/filter.go) 与 [`vision/follow/tracker.go`](../vision/follow/tracker.go) 中针对检测框抖动与指令跳变设计的**三层防抖架构**（One-Euro 框滤波 + 施密特死区滞回 + 油门斜率限幅，含长卡顿 `dt > 0.5s` 限幅不旁路与 `NaN`/时间回跳安全守卫）以及**连续时间 PD 转向 / 角速度云台**的数学原理、代码对应关系与现场调参方法。

> 相关文档：
> - 可插拔检测器与 UltraFace 移植：[`vision-pluggable-detectors.md`](vision-pluggable-detectors.md)
> - 视觉跟随总体设计：[`../vision/README.md`](../vision/README.md)
> - PC 实时调试与 3D 仿真：[`vision-preview-and-sim.md`](vision-preview-and-sim.md)

---

## 1. 问题根源：为什么检测框一抖，小车指令就乱跳？

YOLOv8n 与 UltraFace 都是**逐帧独立推理**的单帧目标检测器。即使人站在摄像头前纹丝不动，由于光照微变、图像噪声、网格量化和锚点边界效应，单帧输出的检测框 $(x, y, w, h)$ 往往会产生 **3%–15%** 的高频来回抖动。

如果不做滤波直接进入控制律，会触发三个连锁问题：
1. **油门抖动**：框高 $h$ 逐帧上下跳变 $\rightarrow$ `throttleFromHeight` 输出的油门一帧高一帧低，甚至单帧遮挡导致框高骤减时瞬间飙满油门；
2. **死区边缘抽搐**：当目标中心刚好停在水平死区边界（$\pm 0.06$）附近来回微晃时，误差在 $0$ 与 $\pm 0.07$ 之间反复横跳 $\rightarrow$ 转向指令在 `0` 和 `±5` 之间高频闪烁；
3. **PD 微分毛刺**：微分项 $\dot{e} = \Delta e / \Delta t$ 本质是高通放大器，原始框的高频抖动会在转向中叠加毛刺。

---

## 2. 总体信号链：原始框关联 vs 滤波框控制

核心架构将**目标关联（选谁）**与**控制计算（怎么开）**分流处理，避免滤波器滞后影响高速运动目标的 IoU 锁存：

```mermaid
flowchart LR
    RAW["检测器输出 []Box"] --> PICK["pickIndex()<br/>IoU ≥ 0.20 + Alpha-Beta 恒速预测<br/>（使用原始框 lastBox 关联）"]
    PICK -->|"原始选中框 rawB"| RAWOUT["Decision.RawSelected<br/>（cmd/preview 画浅青细框）"]
    PICK -->|"原始选中框 rawB"| L1["第一层：boxOneEuro<br/>归一化 (cx, cy, w, h) 自适应低通<br/>静止低频稳态 / 快动高频跟手"]
    L1 -->|"平滑框 filteredBox"| L2H["第二层：horizHyst<br/>施密特触发死区滞回"]
    L1 -->|"平滑框 filteredBox"| L2V["第二层：vertHyst<br/>垂直死区滞回"]
    L1 -->|"平滑框 filteredBox"| TH["框高油门 + 双估距 VETO"]
    L2H -->|"err"| PD["连续时间 PD 转向<br/>P + 低通微分 D (tau=0.10s)"]
    L2V -->|"verr"| PITCH["帧率无关角速度云台<br/>60°/s 限速"]
    TH -->|"thRaw"| L3["第三层：throttleSlewLimiter<br/>加速 35/s、减速 120/s（dt>0.5s 夹紧不旁路）<br/>thRaw=0 旁路立刻急停"]
    PD --> CMD["Command (Throttle, Turn, Pitch)"]
    L3 --> CMD
    PITCH --> CMD
```

---

## 3. 第一层：One-Euro Filter（自适应一阶低通滤波）

代码位置：[`vision/follow/filter.go`](../vision/follow/filter.go)（`oneEuro1D`、`boxOneEuro`）

### 3.1 为什么不用固定系数 EMA（指数滑动平均）？

普通一阶低通 $y_k = \alpha x_k + (1-\alpha) y_{k-1}$ 存在根本矛盾：
- $\alpha$ 设得小（如 `0.15`）：静止时框很稳，但人一走动，框就拖着长长的尾巴滞后半秒，小车转向慢半拍甚至画龙；
- $\alpha$ 设得大（如 `0.70`）：跟手了，但框几乎和没滤波一样抖。

### 3.2 One-Euro Filter 如何同时做到“静止极稳、快动低滞后”？

One-Euro Filter（Casiez et al., CHI 2012）的精妙之处在于**用“经过低通滤波的瞬时速度”动态调整截止频率 $f_c$**：

给定当前帧与上一帧的真实间隔 $\Delta t$（秒）、当前观测值 $x_k$ 和上一拍滤波值 $\hat{x}_{k-1}$：

1. **连续时间平滑系数公式**（RC 低通后向欧拉离散化，保证 5fps 与 60fps 物理截止频率一致）：
   $$\tau(f_c) = \frac{1}{2\pi f_c}, \qquad \alpha(\Delta t, f_c) = \frac{\Delta t}{\Delta t + \tau(f_c)} = \frac{1}{1 + \frac{1}{2\pi f_c \Delta t}}$$

2. **第一步：先对变化率（速度）做低通滤波**：
   $$\dot{x}_k = \frac{x_k - \hat{x}_{k-1}}{\Delta t}, \qquad \hat{\dot{x}}_k = \alpha(\Delta t, f_{c,d})\,\dot{x}_k + \big(1 - \alpha(\Delta t, f_{c,d})\big)\,\hat{\dot{x}}_{k-1}$$
   > **为什么这一步极其关键？**
   > 当人静止不动、检测框以 $+10\,\text{px}, -10\,\text{px}, +10\,\text{px}, -10\,\text{px}$ 高频来回抖动时，$\dot{x}_k$ 不断正负交替，在 $f_{c,d} = 1.0\,\text{Hz}$ 的低通滤波里互相抵消，导致 $|\hat{\dot{x}}_k| \approx 0$！
   > 而当人真正向右持续行走时，$\dot{x}_k$ 同号累积，$|\hat{\dot{x}}_k|$ 迅速升到真实速度！

3. **第二步：按平滑速度动态计算本体截止频率**：
   $$f_c = f_{c,\min} + \beta \cdot |\hat{\dot{x}}_k|$$
   - 静止/微抖：$|\hat{\dot{x}}_k| \approx 0 \Rightarrow f_c \approx f_{c,\min} = 1.2\,\text{Hz}$（30fps 下 $\alpha \approx 0.20$，静止高频抖动衰减 **70%–85%**）；
   - 快速横移：$|\hat{\dot{x}}_k| = 0.6\,\text{frame/s} \Rightarrow f_c = 1.2 + 5.0 \times 0.6 = 4.2\,\text{Hz}$（滞后迅速降到 ~38ms，几乎零拖尾）。

4. **第三步：用动态 $f_c$ 平滑信号本体**：
   $$\hat{x}_k = \alpha(\Delta t, f_c)\,x_k + \big(1 - \alpha(\Delta t, f_c)\big)\,\hat{x}_{k-1}$$

### 3.3 为什么必须对归一化坐标 `[0, 1]` 滤波？

在 `boxOneEuro.filter` 中，先把 $(c_x, c_y, w, h)$ 分别除以 `FrameW` / `FrameH` 归一化到 $[0, 1]$ 再进 One-Euro，输出后再乘回像素坐标并 `ClipBox`。因为像素速度与分辨率成正比，归一化后 $\beta$ 的单位统一为“无量纲斜率”，同一组参数在 `320×240`、`640×480`、`1280×720` 下滤波特性完全一致。

---

## 4. 第二层：施密特触发死区滞回（Schmitt-Trigger Hysteresis）

代码位置：[`vision/follow/filter.go`](../vision/follow/filter.go)（`deadzoneHysteresis`）

普通单阈值死区只有一个门槛 $D$（如 `0.06`）：$|e| \ge 0.06$ 输出 $e$，$|e| < 0.06$ 输出 $0$。当误差在 `0.055 ~ 0.065` 晃动时，转向指令会在 `0` 与 `±5` 之间反复跳变。

施密特触发器拆成**两个门槛**（由 `DeadzoneHysteresis = 0.5` 控制，内门槛 $D_{\text{exit}} = 0.5 \times D = 0.03$）：

- **当前未激活（`active == false`）**：必须超过外门槛 $|e| \ge D$（`0.06`）才启动转向/俯仰；
- **当前已激活（`active == true`）**：持续跟随，直到真正拉回更靠近中心的内门槛 $|e| \le D_{\text{exit}}$（`0.03`）以内才归零。

```text
输出 |err|
  ▲
  │            ┌────────── 激活跟踪（进入后持续跟踪直到 <= 0.03）
  │            │    ▲
  │        ┌───┘    │  超过外门槛 0.06 激活
  │        │        │
  │        ▼ 回到内门槛 0.03 归零
  └────────┴────────┴────────────► |rawErr|
  0       0.03     0.06
         exit     enter
```

水平转向（`horizHyst`）与垂直云台（`vertHyst`）各自维护独立的滞回状态。

---

## 5. 第三层：油门连续时间斜率限幅（带安全急停旁路）

代码位置：[`vision/follow/filter.go`](../vision/follow/filter.go)（`throttleSlewLimiter`）

即使经过 One-Euro 框滤波，如果目标被路人半遮挡导致框高瞬间缩水一半，油门直接跳变仍会让车体猛地前蹿。因此对最终油门加连续时间变化率限制：

- **加速爬坡（$u_{\text{target}} > u_{\text{cur}}$）**：每拍最大增量 $\Delta u_+ = R_{\text{accel}} \cdot \Delta t$（默认 $R_{\text{accel}} = 35\,\text{/s}$，从 0 爬到 25 约 0.7 秒，起步平顺不抬头）；
- **正常减速（$0 < u_{\text{target}} < u_{\text{cur}}$）**：每拍最大减量 $\Delta u_- = R_{\text{decel}} \cdot \Delta t$（默认 $R_{\text{decel}} = 120\,\text{/s}$，比加速快 3 倍以上）；
- **安全急停旁路（$u_{\text{target}} \le 0$）**：**立即置 0，完全绕过斜率限幅**。无论是双估距 `VETO` 否决、人太近达到 `NearHeight`、还是丢目标满 300ms，刹车绝不延迟。

---

## 6. 与连续时间 PD 转向及生命周期复位的配合

1. **连续时间 PD 转向（[`law.go`](../vision/follow/law.go#L315-L343)）**：
   - 使用经过 One-Euro 平滑后的框计算连续水平误差 `rawErr`，用距上次真正见到目标的时间 `seenDt` 计算微分：
     $$\dot{e}_{\text{filt}} = (1-\alpha_d)\dot{e}_{\text{filt}} + \alpha_d \frac{e_k - e_{k-1}}{\Delta t_{\text{seen}}}, \qquad \alpha_d = \frac{\Delta t_{\text{seen}}}{0.10 + \Delta t_{\text{seen}}}$$
   - `turn = clamp(round(err * TurnGain + dErrFilt * TurnKd), -MaxTurn, +MaxTurn)`；
   - 有意**不加积分项 I**：视觉跟随允许在死区内存在微静态偏差，积分项会在小车转向惯性/掉帧期间累积饱和，导致停稳后反向甩尾过冲。
2. **状态复位（防旧目标历史污染）**：
   - **丢目标满 `LostAfter`（300ms）**：清空 `boxFilter`、`horizHyst`、`vertHyst`、`dErrFilt`，并将 `thSlew` 归零；
   - **多人场景切换新目标（`!locked && len(boxes) > 1`）**：立刻复位 `boxFilter`、滞回与微分记忆，防止新目标被旧目标坐标拖尾拉偏；
   - **首帧或非连续时间间隔（`dt < 5ms` 或 `dt > 500ms`）**：滤波器直接对齐当前帧，保证单帧静态图模式（`-image`）与合成单测行为确定。

---

## 7. 参数速查与现场调参指南

在 `cmd/preview` 实时画面中，选中目标会同时画出两个框便于直接对比滤波效果：
- **浅青色细框**：检测器本拍输出的原始框（`Decision.RawSelected`）；
- **亮绿色/金色粗框**：经 One-Euro 平滑后实际驱动控制律的稳态框（`Decision.Selected`）。

| `Params` 参数 | 默认值 | 作用 | 调参方向 |
|---|---:|---|---|
| `BoxFilterMinCutoff` | `1.2` Hz | 静止时框滤波截止频率 | **还是觉得静止框抖**：调小到 `0.6 ~ 0.9`；想完全关闭框滤波设为 `0` |
| `BoxFilterBeta` | `5.0` | 快速移动时截止频率斜率 | **人快走时觉得粗框落后细框太多**：调大到 `8.0 ~ 12.0`；快速移动也有毛刺就调小到 `2.0 ~ 3.5` |
| `BoxFilterDCutoff` | `1.0` Hz | 速度估计低通截止频率 | 一般保持 `1.0` 即可 |
| `DeadzoneHysteresis` | `0.5` | 死区退出/进入门槛比 | 范围 `(0, 1)`，越小滞回越宽；设为 `0` 退化为无滞回死区 |
| `ThrottleMaxAccelPerSec` | `35.0` /s | 油门最大加速爬坡率 | 起步太猛调小到 `20`，太肉调大到 `50`；设为 `0` 不限 |
| `ThrottleMaxDecelPerSec` | `120.0` /s | 非零油门减速变化率 | 正常减速斜率（注意：目标为 `0` 时永远立刻刹停） |
| `TurnKd` | `8.0` | 转向 PD 微分阻尼增益 | 高速左右画龙调大到 `10 ~ 14`；转向发抖调小到 `4 ~ 6` |
