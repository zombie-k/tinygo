# 核心算法原理与数学推导

本文档集中给出本项目固件控制层、传感器滤波、树莓派视觉跟随与嵌入式硬件机制的**数学模型、公式推导、边界条件与工程权衡**，与当前代码实现（`firmware/control`、`firmware/internal/apprun`、`firmware/board`、`vision/follow`、`host/desktop/autotune.py`）一一对应。

---

## 1. 编码器闭环速度环：前馈 + 增量式 PID 推导

代码位置：`firmware/control/speed.go`

### 1.1 物理量纲与前馈基准

设左/右轮目标速度百分比为 $r \in [-100, 100]$，标定满速时每个 $T_s = 50\text{ ms}$ 周期的编码器 4 倍频脉冲数为 $P_{\max}$（`MaxPulsesL/R`），则本周期期望脉冲数（setpoint）为：

$$
y^*(k) = \frac{r \cdot P_{\max}}{100}
$$

方向修正后的实测脉冲数为 $y(k) = \text{raw}(k) \cdot s_{\text{enc}}$（$s_{\text{enc}} \in \{+1, -1\}$），第 $k$ 拍跟踪误差为：

$$
e(k) = y^*(k) - y(k)
$$

直流电机在稳态下满足近似线性关系 $\omega \propto u_{\text{PWM}}$，因此将目标百分比 $r$ 直接作为**前馈项（Feedforward）**，反馈控制器只需补偿电池压降、地面摩擦变化与电机个体差异，大幅降低积分器负担。

### 1.2 从位置式 PID 到增量式 PID 的差分推导

标准离散位置式 PID（反馈修正量 $u_{\text{fb}}(k)$）：

$$
u_{\text{fb}}(k) = K_p e(k) + K_i \sum_{j=0}^{k} e(j) + K_d \bigl(e(k) - e(k-1)\bigr)
$$

写出上一拍 $k-1$ 的表达式并两式相减，得到**增量（速度式）PID**：

$$
\Delta u(k) = u_{\text{fb}}(k) - u_{\text{fb}}(k-1) = K_p \bigl(e(k) - e(k-1)\bigr) + K_i e(k) + K_d \bigl(e(k) - 2e(k-1) + e(k-2)\bigr)
$$

因此真正的闭环反馈输出必须**累加增量**：

$$
u_{\text{fb}}(k) = \text{clamp}\!\Bigl(u_{\text{fb}}(k-1) + \frac{\Delta u(k)}{1000},\; -100 - r,\; 100 - r\Bigr)
$$

$$
u(k) = r + u_{\text{fb}}(k) \in [-100, 100]
$$

> **工程警示（为何不能写成 $u(k) = r + \Delta u(k)$）**：  
> 若遗漏对 $\Delta u(k)$ 的累加而直接加在前馈 $r$ 上，则在稳态恒定负载下 $e(k) = e(k-1) = e(k-2) = e_0 \neq 0$，此时 $K_p$ 差分项为 $0$、$K_d$ 二阶差分项为 $0$，仅剩 $K_i e_0$ 充当纯比例项，**系统完全丧失积分作用（永远存在稳态静差）**；更严重的是，当转速首次追上目标（$e: e_0 \to 0$）时，$K_p(0 - e_0) = -K_p e_0$ 会直接从前馈 $r$ 中扣除，导致电机瞬间反向刹车冲击。  
> 在代码 `speed.go` 中通过 `×1000` 精度（0.001% PWM）累加器 `corrL/corrR` 显式累加未截断的 $\Delta u$（避免 $|K_i e| < 1000$ 时每拍被整数除法截断为 0），并将 `corr` 钳位在 $[-100 - r, 100 - r] \times 1000$；同时加入**条件积分抗饱和（Conditional Integration）**：当输出触及 $\pm 100$ 或 `SlewLimit` 斜坡上限且积分项继续推向饱和侧时冻结本拍积分，抑制起步加减速过冲。

### 1.3 斜坡限幅、死区补偿与堵转保护

1. **斜坡限幅（Slew Rate Limit）**：$|u(k) - u(k-1)| \le S_{\max}$（默认 $30\% / 50\text{ ms}$），抑制直流电机阶跃启动电流浪涌（避免拉跌 Blue Pill 3.3V 稳压导致复位）。开环模式（如 `tt` 固件）同样复用该斜坡；唯独 $r = 0$ 时直接输出 $0$ 保证急停瞬时生效。
2. **静摩擦死区补偿（Deadzone）**：若 $0 < |u| < u_{\min}$（`MinPWM`，默认 5%），抬升至 $\text{sgn}(u) \cdot u_{\min}$，消除低占空比下电机克服不了静摩擦导致的积分死区。
3. **堵转锁存（Stall Detection）**：若 $|u| \ge u_{\text{stall}}$（默认 60%）且 $|y(k)| < \max(1, P_{\max}/10)$ 连续超过 $N_{\text{stall}}$ 拍（默认 20 拍 = 1s），锁存 `FAILSAFE_STALL` 并撤销武装，防止 H 桥与电机过流烧毁。

---

## 2. 上位机联动自动 PID 调参原理（FOPDT + IMC + 在线坐标寻优）

代码位置：`host/desktop/autotune.py`

### 2.1 一阶惯性加纯滞后模型（FOPDT）辨识

直流减速电机 + 50ms 编码器采样窗口 + 100ms 遥测链路可建模为一阶惯性加纯滞后（First-Order Plus Dead-Time）对象：

$$
G(s) = \frac{K}{\tau s + 1} e^{-\theta s}
$$

其中：
- $K = \Delta y_{\infty} / \Delta u$：对象直流增益（稳态 50ms 脉冲增量 / 占空比增量）
- $\tau$：机电惯性时间常数（s）
- $\theta$：等效纯滞后时间（s，包含驱动/采样/通信延迟）

上位机在开环模式（`SetClosedLoop(0)`）下发单次阶跃 $0 \to U_{\text{step}}$，记录遥测响应曲线 $y(t)$，用 **Smith 两点法** 读取响应达到稳态值 $28.3\%$ 和 $63.2\%$ 的时刻 $t_{28.3}$ 与 $t_{63.2}$（对归一化一阶响应 $1 - e^{-(t-\theta)/\tau}$，有 $-\ln(1-0.283) \approx 0.333$、$-\ln(1-0.632) \approx 1.000$）：

$$
\tau = 1.5 \cdot (t_{63.2} - t_{28.3}), \qquad \theta = t_{63.2} - \tau
$$

### 2.2 内模控制（IMC）初始 PID 综合公式

相比经典 Ziegler-Nichols（容易给出 ~25% 过冲，不适合小车），**IMC（Internal Model Control）PI 规则**引入期望闭环时间常数 $\lambda = \max(0.8\tau, 1.5\theta, 0.15\text{ s})$，保证无剧烈振荡的阻尼响应：

$$
K_p^{\text{cont}} = \frac{\tau}{K (\lambda + \theta)}, \qquad T_i = \tau
$$

换算为固件每 $T_s = 0.05\text{ s}$ 离散周期、增益放大 $1000\times$ 的参数：

$$
K_p^{\text{fw}} = \text{clamp}\!\left(\text{round}\!\left(1000 \cdot K_p^{\text{cont}}\right),\; 50,\; 5000\right)
$$

$$
K_i^{\text{fw}} = \text{clamp}\!\left(\text{round}\!\left(1000 \cdot K_p^{\text{cont}} \cdot \frac{T_s}{T_i}\right),\; 20,\; 5000\right), \qquad K_d^{\text{fw}} = 0
$$

> 说明：由于固件已自带前馈项 $r$，实际闭环反馈只需修正偏差，IMC 给出的保守初值可直接安全上车，再进入第 3 阶段闭环在线微调。

### 2.3 闭环在线评分与坐标下降寻优

在闭环模式（`SetClosedLoop(1)`）下发 $0 \to 50\%$ 阶跃，基于 100ms 遥测序列计算综合代价值：

$$
J = \underbrace{\sum_{k} t_k \cdot |e_k|}_{\text{ITAE（时间加权绝对误差）}} + w_o \cdot M_p + w_s \cdot e_{ss} + w_z \cdot N_{\text{zc}}
$$

其中 $M_p$ 为超调百分比，$e_{ss}$ 为后 40% 窗口的平均绝对稳态误差，$N_{\text{zc}}$ 为误差过零次数（惩罚高频振荡）。寻优器围绕 IMC 初值沿 $(K_p, K_i)$ 坐标轴自适应微调并自动校验安全门（任意拍出现 `FAILSAFE`/堵转/遥测超时立即发送 `System.Stop` 中止）。

---

## 3. 五路循迹误差与变步长 PID 推导

代码位置：`firmware/control/line.go`、`firmware/control/pid.go`、`firmware/control/mode.go`

### 3.1 加权质心误差

5 路传感器逻辑有效位 $b_i \in \{0, 1\}$（已对低有效 GPIO 取反），对应对称权重 $w = [-200, -100, 0, +100, +200]$（`LINE_TRACKING1_RIGHTMOST` 时整体取反，保持**正误差 = 线在右 = 需右转**）：

$$
e_{\text{line}} = \frac{\sum_{i=0}^{4} b_i w_i}{\sum_{i=0}^{4} b_i} \quad \Bigl(\sum b_i > 0\Bigr)
$$

完全丢线（$\sum b_i = 0$）时沿最后一次有效误差符号外推 $\pm 300$ 并降速至 `level/2` 搜索；超过 `LineLostMs`（200ms）按策略停车并调用 `st.PID.Reset()`，防止残留积分在重新寻回黑线时引发反向甩尾。

### 3.2 离散步长自适应 PID（`ComputeErrorDt`）

设标称控制周期 $T_0 = 10\text{ ms}$，实际步长 $\Delta t \in [5, 100]\text{ ms}$：

$$
I(k) = \text{clamp}\!\Bigl(I(k-1) + e(k)\cdot\frac{\Delta t}{T_0},\; \pm I_{\max}\Bigr), \qquad D(k) = \bigl(e(k) - e(k-1)\bigr)\cdot\frac{T_0}{\Delta t}
$$

当主循环严格保持 10ms 时退化为标准定周期公式；当出现偶发超拍时，积分不欠算、微分不误放大。

---

## 4. 混控几何：Ackermann vs Arcade

代码位置：`firmware/control/actuator.go`

- **差速混控（`ArcadeMix`）**：$L = t + u,\; R = t - u$。若 $M = \max(|L|, |R|) > 100$，两侧同除以 $M/100$ 保持转向比 $L/R$ 不失真（避免单侧截断导致满油门时无法转弯）。
- **阿克曼混控（`AckermannMix`）**：前轮由舵机转向，后轮外侧保持油门、内侧按转向幅度减速：
  - 右转（$u > 0$）：$L = t,\; R = t(100-u)/100$
  - 左转（$u < 0$）：$L = t(100+u)/100,\; R = t$
- **转向舵机脉宽映射（`TurnPulseNs`）**：以 $c = P_{\text{mid}} + P_{\text{trim}}$ 为锚点向机械端点 $[P_{\min}, P_{\max}]$ 分段线性插值，确保 `turn = 0` 与急停安全帧严格对齐同一物理直线中位，且 `TrimNs` 永远不会把舵机推出机械限位。

---

## 5. 超声波三点中值滤波与避障 FSM

代码位置：`firmware/internal/apprun/sonar_filter.go`、`firmware/control/avoid.go`

- **为何用 3 点中值而非滑动均值**：HC-SR04 在电机 EMI 或斜墙多径反射下常产生孤立极端值（如真实 600mm 中夹一帧 30mm 假回波）。滑动均值会被单次尖峰拉低至触发避障阈值；3 点中值 $\text{med}(x_{k-2}, x_{k-1}, x_k)$ 可 100% 滤除单帧孤立尖峰，仅引入 1 拍（50ms）群延迟。声呐舵机换角时调用 `SonarFilter.Reset()`，防止上一角度样本污染新扇区。
- **避障 FSM 安全边界**：
  - 45° 滞回优先必须同时满足 $d_{45^\circ} \ge d_{\text{thresh}}$ 且 $d_{45^\circ} \ge d_{90^\circ} - H$，绝不转向低于安全阈值的阻塞扇区。
  - 增加单次避障全流程 10s 硬超时（`AVOID_MAX_TOTAL_MS = 10_000`），防止异常状态长期滞留。

---

## 6. 树莓派视觉跟随：YOLOv8n 预处理与单目测距推导

代码位置：`vision/detect/yolo/{yolo.go,ort.go}`、`vision/follow/{tracker.go,geometry.go,filter.go}`、`edge/agent`

### 6.1 Letterbox 双线性插值与坐标逆映射

原图尺寸 $(W, H)$ 缩放至模型输入 $S \times S$（$S = 320$）：

$$
s = \min\!\left(\frac{S}{W},\; \frac{S}{H}\right), \qquad \text{pad}_x = \frac{S - sW}{2}, \qquad \text{pad}_y = \frac{S - sH}{2}
$$

像素中心对齐的逆采样坐标为：

$$
x_{\text{src}} = \frac{x + 0.5 - \text{pad}_x}{s} - 0.5, \qquad y_{\text{src}} = \frac{y + 0.5 - \text{pad}_y}{s} - 0.5
$$

`FillInputBGR` 直接在 OpenCV 连续 BGR 字节缓冲上做四邻域双线性插值并一次完成 `BGR → RGB` 与 `/255` 写入 NCHW 张量，彻底避免 `image.Image.At().RGBA()` 动态派发与每帧 1.2MB 堆分配。模型输出框经 `MapBox` 逆变换后再经 `ClipBox` 裁剪至 $[0, W] \times [0, H]$。

### 6.2 单目双估距交叉验证与底边截断边界

- **针孔框高估距**：由垂直视场角 $\text{VFOV}$ 得像素焦距 $f_y = \frac{H/2}{\tan(\text{VFOV}/2)}$，则 $d_{\text{box}} = \frac{H_{\text{person}} \cdot f_y}{h_{\text{box}}}$。
- **云台俯仰角三角估距**：俯角 $\alpha = (\theta_{\text{servo}} - \theta_{\text{level}})\cdot s_{\text{pitch}}$，在 $|\alpha| \ge 5^\circ$ 时 $d_{\text{pitch}} = \frac{h_{\text{cam}} - h_{\text{torso}}}{\tan \alpha}$。
- **失效边界保护**：上述两式均依赖“全身完整入画、脚着地、框中心 = 身高/2”。当人框贴近画面底边（$y + h \ge 0.96 H$）或顶部（$y \le 0.04 H$）时全身假设失效，此时跳过距离否决以避免近距离误停车。

### 6.3 无撕裂三缓冲、帧率无关控制律与恒速预测 IoU 锁

- `FrameSlot` 采用严格置换三缓冲（`writeIdx / readyIdx / readIdx`）：采集与推理绝不访问同一像素切片，消除高帧率采集覆盖推理内存的数据竞争与画面撕裂；超过 300ms 无新帧时按 100ms 节拍向 `Tracker` 喂 `nil` 归零油门并平滑回中云台。
- `vision/detect/yolo/ort.go` 根据 ONNX 模型静态输入/输出张量动态适配分辨率（如 `256×256 / 1344`、`320×320 / 2100`、`640×640 / 8400`），无需改代码重编。
- 控制律实现帧率解耦：水平转向采用连续时间一阶低通 PD（`Turn = err·TurnGain + TurnKd·d(err)/dt`），俯仰云台按角速度 `PitchMaxDegPerSec`（默认 `60°/s`）随真实 `dt` 限速；目标连续性锁结合 Alpha-Beta 恒速框预测，在树莓派 5fps 横向走动时仍可维持 IoU ≥ 0.20 锁存。

---

## 7. STM32F103 硬件看门狗与 DMA 中断临界区

- **IWDG（`firmware/board/iwdg.go`）**：独立内部 RC 时钟 $\text{LSI} \approx 40\text{ kHz}$，预分频 `/64`（`PR=4`）得 $625\text{ Hz}$（$1.6\text{ ms/tick}$），1000ms 超时对应重装载值 `RLR = 625`。在启动校准完成后开启，主循环每 10ms 写 `KR = 0xAAAA` 喂狗。
- **OLED DMA 中断保护（`firmware/driver/oled/abort_stm32f103.go`）**：`abortActiveDMA()` 在 `interrupt.Disable()` 临界区内完成 `DMA1.CH[5]` 停止、`I2C1.CR2.DMAEN` 清除、`STOP` 发送、`d.busy = 0` 与 `i2cbus.Unlock()`，消除与 `dma1Channel6ISR()` 的并发竞态。


---

## 9. Auto 巡航 IMU 航向保持（Heading-Hold PI）

### 9.1 问题建模（为何 TT 开环直行必然跑偏）

TT 两轮差速车无轮速编码器，左右电机在低占空比（20%–30%）下的静态摩擦与转速常存在 10%–25% 的固有差异。当 `AVOID_IDLE` 仅输出 `Left = Right = cruise` 时，车辆会以恒定角速度 $\omega_0 \neq 0$ 持续画弧。

### 9.2 控制律与符号约定（`firmware/control/avoid.go` `avoidCruiseHeadingTurn`）

与 `avoidTurnDone` 保持完全一致的偏航符号约定（右转为正、左转为负）：

$$e_k = (\psi_{\text{ref}} - \psi_k) \cdot \text{YawSign} \quad (\text{单位：}0.01^\circ)$$

- 车辆向右偏（$\psi_k > \psi_{\text{ref}}$）时 $e_k < 0 \Rightarrow u_{\text{turn}} < 0$，经 `ArcadeMix` 使左轮减速、右轮加速，将车头向左拉回；
- 车辆向左偏时 $e_k > 0 \Rightarrow u_{\text{turn}} > 0$，向右拉回。

离散 PI 控制律（每 10ms 主循环执行一拍）：

$$u_P = \frac{e_k \cdot K_p}{10000}, \qquad I_k = \operatorname{clamp}\!\left(I_{k-1} + e_k,\; \pm I_{\max}\right), \qquad u_I = \frac{I_k \cdot K_i}{10^6}$$

$$u_{\text{turn}} = \operatorname{clamp}\!\left(u_P + u_I,\; \pm \min(\text{HeadingHoldMaxTurn},\; \text{cruise})\right)$$

关键工程保护：

1. **死区与积分保持**：当 $|e_k| \le \text{HeadingHoldDeadbandCentiDeg}$（默认 `100` = $1.0^\circ$）时置 $e_k = 0$，消除陀螺微抖，但**保留已学得的 $I_k$ 偏置**，持续抵消左右电机固有转速差。
2. **抗饱和与防内轮反转**：积分输出上限钳位在 `maxTurn / 2`；总转向 `maxTurn` 不超过当前 `cruise`，保证直行纠偏时内侧轮最慢只降到 `0`，不发生突然反转。
3. **无 IMU 安全退化**：当 `!in.IMUOK`（未接 MPU6050、I2C 异常或校准失败）、`YawSign == 0` 或 `HeadingHoldKp <= 0` 时，自动清空 `CruiseYawSet/CruiseIntegral` 并返回 `turn = 0`，退化为原始 `Left = Right = cruise`，绝不误动作。
4. **生命周期重锁**：遇障进 `AVOID_STOPPING`、停车（`Level == 0`）、解除武装或避障 `Cooldown` 结束 `ResetAvoid` 后自动解锁；下一拍恢复直行时重新锁定新的前进航向。

### 9.3 参数位置与实车整定

参数位于 `firmware/app/arcade/tt/config.go`（`HeadingHoldKp / Ki / Kd / DeadbandCentiDeg / MaxTurn`）：
- **直行左右画龙（振荡）**：减小 `HeadingHoldKp`（如 `180 → 110`）或微增死区（`100 → 150`）；
- **仍缓慢偏向一侧**：增大 `HeadingHoldKi`（如 `25 → 45`）；
- **一启动就越拐越偏**：正反馈，核对 `YawSign` 与 `mpu.SetYawAxis` 方向（须满足顺时针右转 90° 时 OLED `Y:` 为 `+90`）。
