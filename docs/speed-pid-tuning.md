# 速度环 PID 调参指南（板端扫描 + 上位机自动联动）

闭环在 `firmware/control/speed.go`：每 **50ms** 用编码器脉冲做**前馈 + 增量式 PID**（带 `corr` 累加器与输出抗饱和限幅），再经斜坡限幅 / 死区补偿 / 堵转保护。增益约定 **×1000**（`Kp=500` 表示 $0.500$）。完整数学推导见 [`algorithms-and-theory.md`](algorithms-and-theory.md) §1–§2。

本项目提供**两套自动化调参方案**，按场景选用：

| 方案 | 入口 | 优点 | 适用场景 |
|------|------|------|----------|
| **方案 A（推荐）：上位机在线联动自动调参** | `host/desktop/autotune.py` | **无需重烧固件**，直接连生产固件（`akeman`/`arcade`/`follow`）经 UART/蓝牙自动完成辨识 → IMC 综合 → 闭环寻优，支持离线 `--simulate` 仿真预演 | 生产固件已烧录、日常换电池/换地面/实车微调 |
| **方案 B：板端独立扫描例程** | `firmware/examples/speed_pid_tune` | 不依赖上位机，直接测 `EncoderSign`/`MinPWM`/`MaxPulses` 并扫 `Kp`/`Ki` | 首次装机摸底、没有蓝牙/串口联调环境 |

---

## 1. 上位机联动自动 PID 调参（方案 A）

`host/desktop/autotune.py` 完全复用现有 `pkg/protocol` v1 命令（`SetMode(Link)` → `SetReady(1)` → `SetClosedLoop` → `SetMaxPulses` → `SetSpeedPID` → `SetWheel` + 100ms 遥测 `speed_l`/`speed_r`），**不改动协议与固件命令号**。

### 1.1 自动执行流程

1. **安全握手**：进入 Link 并武装，确认收到有效遥测且无 `FAILSAFE`。
2. **Stage 1 — 开环阶跃辨识（FOPDT）**：关闭闭环（`SetClosedLoop(0)`），下发开环阶跃（默认 `0 → 60%`），由 100ms 遥测记录左右轮 `counts/s` 响应曲线：
   - 校验编码器极性（若为负立即报错提示修改 `EncoderSign` 并停机）；
   - 按比例外推满速 50ms 脉冲基准 `MaxPulsesL / MaxPulsesR`；
   - 用 Smith 两点法（$t_{28.3\%}, t_{63.2\%}$）辨识对象模型 $G(s) = \frac{K}{\tau s + 1} e^{-\theta s}$。
3. **Stage 2 — IMC 理论初值综合**：依据 $(K, \tau, \theta)$ 计算无剧烈振荡的保守初始 `(Kp, Ki, Kd=0)`（自动换算为固件 `×1000` 单位）。
4. **Stage 3 — 闭环在线验证与坐标寻优**：下发 `SetMaxPulses` + `SetSpeedPID` + `SetClosedLoop(1)`，对 50% 目标阶跃采集响应并计算 **上升时间 $t_r$、超调 $M_p\%$、调节时间 $t_s$、稳态误差 $e_{ss}\%$、过零振荡次数 $N_{\text{zc}}$、ITAE 代价**，自动沿 $(K_p, K_i)$ 坐标微调寻优。
5. **自动安全停机与配置输出**：无论成功、失败或 `Ctrl+C`，退出前一律下发 `SetWheel(0,0)` + `System.Stop`；结尾打印可直接粘贴进 `config.go` 的 `control.SpeedConfig{...}` 块与 JSON 报告。

### 1.2 使用命令

```bash
# 1) 无需硬件：先用内置一阶电机仿真模型跑通全流程与分析报告
python3 host/desktop/autotune.py --simulate

# 2) 连接真实小车（必须先架起车轮！）
python3 host/desktop/autotune.py --port /dev/rfcomm0 --baud 115200 --report /tmp/pid_report.json
```

---

## 2. 控制量与人工复核要点

| 量 | 含义 | 关注标准 |
|----|------|----------|
| `EncoderSign` | 编码器方向（前进为正） | 错则正反馈飞车或立刻堵转锁存 |
| `MaxPulsesL/R` | 满速 50ms 脉冲数 | 必须左右分开实测；偏小易过冲/误锁 |
| `MinPWM` | 静摩擦死区最小占空比 | 刚好能连续转动，默认 5% |
| `Kp` | 增量比例项（×1000） | 响应快且无高频抽搐（典型 200–1200） |
| `Ki` | 增量积分项（×1000） | 1s 内消除稳态静差且无低频晃动（典型 100–800） |
| `Kd` | 二阶差分项（×1000） | 轮速编码器量化噪声大，默认保持 `0` |
| `SlewLimit` | 每 50ms 最大 PWM 步长 | 开/闭环共用，默认 30%，抑制起步电流浪涌 |

关注优先级：**方向对 → MaxPulses 准 → 不振 → 静差小 → 起步不猛**。

---

## 3. 板端独立扫描例程（方案 B）

```bash
./scripts/flash.sh ./firmware/examples/speed_pid_tune
python3 -m serial.tools.miniterm /dev/ttyUSB0 115200
```

按顺序自动执行 `EncoderSign → MaxPulsesL/R → MinPWM → Kp 扫描 → Ki 扫描 → 验证阶跃`，串口输出：

```text
CSV stage=kp kp=500 ki=0 iae=1200 zc=2 over=40 steady=8 score=1380
```

- `iae` 越小越好；`zc` 应控制在 `0–2`（`≥4` 表示振荡）；`steady` 趋近 `0`；架空测试不应出现 `LOCK`。

---

## 4. 结果回填与安全须知

1. 将自动调参结尾输出的 `Speed: control.SpeedConfig{...}` 复制到对应车型 `firmware/app/{akeman,arcade,follow}/config.go`。
2. **安全**：自动调参会执行开环阶跃与多次闭环阶跃，**首次必须架起车轮**；落地后受地面摩擦与电池内阻影响，若出现轻微过冲，将 `Kp`、`Ki` 下调 15%–25% 即可。
3. 实车验收结果回填至 [`verification.md`](verification.md)。
