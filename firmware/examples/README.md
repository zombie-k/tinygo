# firmware/examples — STM32 外设实机示例

本目录是**可直接 `tinygo flash` 到 Blue Pill 的单外设示例**，用于接线确认、
方向/极性标定和驱动冒烟测试；它们不是生产入口，也不参与两车固件构建。
所有示例使用 `firmware/driver/*` 与 `board.Akeman` 引脚（`board.Arcade` 与之同板、引脚完全一致，均 `Tracking5 = PC14`）。

> **安全**：`motor`、`manual_ps2`、`manual_motor_sonar`、`motor_calib`、`speed_pid_tune`、`servo`、`servo_ps2` 会真实驱动执行器。
> 首次运行必须架起车轮；`motor`/`manual_ps2`/`manual_motor_sonar` 须 START 解锁；`speed_pid_tune` 含满速开环与多次阶跃。

## 示例一览

| 目录 | 外设 | 接线/要点 | 输出 |
|------|------|-----------|------|
| `oled` | SSD1306 回归 | I2C1 PB6/PB7，0x3C，400kHz | Flush/Async/像素/Busy/抢占等分阶段断言 |
| `oled_demo` | SSD1306 轻量冒烟 | 同上 | 主仓三阶段：count → live → preempt |
| `bluetooth` | HC-05 ↔ UART1 | TX/RX=PA9/PA10（与上位机同口，不占新脚） | OLED 计数 + 应答 `System.Ping` |
| `ps2` | PS2 手柄接收器 + OLED | CLK/SEL/CMD/DAT=PA5/PA4/PA3/PA2，DAT 上拉；OLED 可选 | 按键/摇杆 + OLED 状态 + UART |
| `motor` | TB6612 + PS2 + OLED | TIM4 20kHz PWM；PS2 PA5..PA2；OLED 0x3C；须 TIM1 节拍补丁 | START 解锁；十字键↑↓油门 ←→差速；○ 上锁；× 刹车 |
| `motor_lr` | TB6612 + 编码器 + PS2 + OLED（左右轮独立） | TIM4 20kHz + 左 TIM2（PA0/PA1）/ 右 TIM3（PA6/PA7）编码器（50ms）；不做混控 | START 解锁；左 ↑/↓/LY、右 △/□/RY；L1/R1 调档、L2 清零；自动判编码器通断/左右反接/相序 |
| `manual_ps2` | motor + servo_ps2 合并 | 电机 + PCA9685 ch0/ch15 + PS2 + OLED；须 TIM1 节拍 | 十字键/LY 开车、LX 转向、RY 云台；START 解锁；○/SELECT 停+回中 |
| `manual_motor_sonar` | manual_ps2 + 超声 + 编码闭环 | 同上 + PB10/PB11；左 TIM2（PA0/PA1）/ 右 TIM3（PA6/PA7）正交解码；follow 同一组 SpeedConfig | 开车方式同 manual_ps2；OLED 出 mm 和速度环 PWM |
| `motor_calib` | TB6612 极性标定 | 同上；OLED + UART 提示 | Invert/Swap/Deadzone 4 阶段标定 |
| `turn_calib` | 差速原地转向 + MPU6050 角度标定 | TIM4 电机 + I2C1 MPU6050/OLED + PS2/串口单键 | 复现 `avoid.go` 转向判据；输出切停角、停稳角、过冲角与耗时，支持动态调容差/转速/刹车方式 |
| `speed_pid_tune` | 速度环自动调参 | 电机+编码器+OLED；须架起车轮；TIM1 节拍补丁 | Sign/MaxPulses/MinPWM → Kp/Ki 扫描；UART 出 SpeedConfig |
| `sonar` | HC-SR04 + PS2 + 云台 + OLED | Trig/Echo=PB10/PB11；PCA9685 ch15；PS2 PA5..PA2；OLED 0x3C | RY 云台；○/START 回中；OLED/串口出 mm |
| `line` | 五路循迹 | T1..T5=PA15/PB3/PB4/PB5/PC14；先关 JTAG | raw 电平 + 取反后的压线位 |
| `mpu6050` | MPU6050 | I2C1 PB6/PB7，0x68；启动静止 2s 校准 | yaw 0.01° + healthy |
| `servo` | PCA9685 舵机 | I2C1 PB6/PB7，0x40；ch0 转向/ch1 云台 | 角度循环 |
| `servo_ps2` | PS2 + PCA9685 | 同上 + PS2 PA5/PA4/PA3/PA2；OLED 可选 | LX 转向 / RY 云台 ch15 |
| `encoder` | TIM2/TIM3 编码器 | 左 TIM2（PA0/PA1）、右 TIM3（PA6/PA7），4 倍频 | 50ms 增量 + counts/s |
| `watchdog_dma` | IWDG 看门狗 + OLED DMA + 超声中值滤波 | I2C1 0x3C + PB10/PB11 + `board.EnableWatchdog(1000)` | LED 500ms 心跳、OLED 实时中值距离、可选 `simulateHang=true` 触发硬件复位 |

`internal/{demo,exoled,exps2,hostlink}` 为示例共享辅助包（UART 输出、OLED/PS2 封装、上位机帧解析），不是示例入口，不要直接烧录。
其中 `internal/hostlink` 解析上位机帧并写入 `hostlink.State`。`motor`、`manual_ps2`、
`manual_motor_sonar`、`servo_ps2`、`sonar` 每圈 `Poll`：Link 武装后的 Drive/Wheel 覆盖手柄油门；
转向角/脉宽/回中与声呐云台角度直接赋值。每 100ms 上报一帧 System.Telemetry，
桌面状态栏显示武装、PS2、Link、距离和左右轮指令。桌面端先连串口再开「UART 驾驶」。

## 构建 / 烧录

单个示例：

```bash
tinygo build -target=bluepill -size short -o /tmp/oled_example.elf ./firmware/examples/oled
tinygo flash -target=bluepill ./firmware/examples/oled
```

全部示例构建（输出只到 `/tmp`）：

```bash
scripts/build-examples.sh
```

串口日志统一 115200 8N1，可用：

```bash
python3 host/desktop/main.py --list-ports
python3 -m serial.tools.miniterm /dev/ttyUSB0 115200
```

> `pyserial` 的 `miniterm` 需要安装 pyserial；没有串口工具时也可以只看
> OLED/LED 现象。

## 各示例的实车判据

### oled / oled_demo

- `oled`：多阶段回归；任一步失败 UART/`FAIL` + LED 快闪。详见该目录 README。
- `oled_demo`：对齐主仓三阶段冒烟；phase3 数字应持续增加，不卡在旧帧。
- 若全黑：查 0x3C、PB6/PB7 上拉、共地、3.3V；示例会先 `RecoverI2C`。

### ps2

- 上电打印 `config ok` 和手柄类型；按 SELECT/START/L1/R1 等看 `btn=...`。
- 摇杆中心约 0，范围约 ±90；若方向相反，交换对应 `GetStick` 符号前先
  核对接线（驱动已按硬件约定归一化）。
- 读失败会打印 `read failed` 并保留上一状态；反复失败查 3.3V/接线/接收器
  模式。

### motor / manual_ps2 / manual_motor_sonar / motor_calib / speed_pid_tune

- **架起车轮**。`motor`：START 后十字键 ↑↓ 油门、←→ 差速（左摇杆可回落）；○ 上锁；× 刹车。
- `manual_ps2`：同上 + LX 转向 ch0 + RY 云台 ch15；○/SELECT 停车并舵机回中；失联自动 Stop。
- `manual_motor_sonar`：同上再加 HC-SR04、正交编码和 follow 的速度环；屏幕 `P` 为速度环算出的 PWM（出现 `STALL` 且 LED 仍翻转表示堵转保护生效而非死机）。
- **`motor_calib`（4 阶段标定，详见 [`docs/motor-calibration.md`](../../docs/motor-calibration.md)）**：① 仅左/仅右 +30 应前进 → ② 双轮 ±40 同向核对 → ③ `(40,0)/(0,40)` 动错边则改 `SwapLR` → ④ 低速 1..8 找停转边界作 `Deadzone`；改顶部 `calib` 重烧复验后抄入各车 `config.go`。
- **`speed_pid_tune`**：自动测 `EncoderSign`/`MaxPulses`/`MinPWM` 并扫描 `Kp`/`Ki`（串口输出 CSV 与 `SpeedConfig`）；若极性已知可先改 `main.go` 顶部 `motorCalib`，详见 [`docs/speed-pid-tuning.md`](../../docs/speed-pid-tuning.md)。
- 若电机不转：查 TB6612 STBY、电池、PB8/PB9；极性用 `Calib`，勿改混控符号。

### sonar

- 手柄握手后：RY 控声呐云台 0..180°（中位 90°），○ / START 回中；OLED
  显示 `RY/ang` 与 `mm=...`；串口约每秒一行。
- 无手柄时进入 ranging-only：云台保持 90°，仍测距+OLED，LED 继续闪。
- 卷尺对比 0.2/0.5/1/2m；有效时 `mm=...`，尚无有效回波时 `mm=----`。
- 4m 外无回波正常；持续无距离查 DWT、5V、Trig/Echo 交叉；云台不动查
  PCA9685 0x40 / ch15 / 5V 共地。

### line

- 白底时 `raw=11111`、`line=00000`；压黑线对应位 `raw=0`、`line=1`。
- T1..T3 恒 0：忘了 `board.DisableJTAG()` 或 JTAG 未释放。
- 线序与车体方向不符：记录实际位序，再改生产配置的 `LineOrder`。

### mpu6050

- 上电保持静止 2s；成功后打印 `calibrated`，转动板子看 yaw 变化。
- `Healthy=0`/`New failed`：查 0x68、I2C 上拉、3.3V；未校准的 yaw
  不得用于转向终止。

### servo

- ch1 云台在 45°/90°/135° 间摆动；ch0 仅 AkeMan，60°/90°/120°。
- 舵机嗡嗡响/电流大：立即断电，检查机械端点/连杆；不要靠改
  `Min/MaxPulseNs` 硬顶。舵机用 5V 独立供电并共地。

### servo_ps2

- 手柄握手成功后：LX 控转向，RY 控声呐云台 ch15（0..180°）；○ / START 回中。
- OLED 显示 `LX/us` 与 `RY/ang`；串口每约 0.4s 打一行。
- 不驱动电机。Arcade 无 ch0 时只观察云台，或把 `pins` 改成 `board.Arcade`。

### encoder

- 手推前进时 `dL/dR` 同号；反号时记录并改 `EncoderSign`。
- 架起车轮、开环满速直行 50ms 的增量就是 `MaxPulsesL/R` 标定值；把
  该值填入 `config.go` 或通过 `maxpulses` 命令下发。
- 永远为 0：查左 TIM2（PA0/PA1）、右 TIM3（PA6/PA7）、定时器/上拉；首个 50ms 窗口会被丢弃。

### watchdog_dma

- 正常运行时 LED 每 500ms 翻转、串口每秒打印 `[watchdog_dma] alive`、OLED 第 2 行显示三点中值滤波距离（100ms DMA 强断恢复由 `apprun.DisplayRunner` 护航）。
- 验证 IWDG 复位：将 `main.go` 中 `const simulateHang = true` 后重烧，运行 3s 进入死循环，约 1s 后（`board.EnableWatchdog(1000)`）MCU 应硬件复位并重打 `[watchdog_dma] boot`。

## 限制

- 示例只验证单个外设，不包含安全状态机、Link、模式仲裁；不能替代两车
  固件或实车清单。
- 所有示例均未在实车回填结果；`docs/verification.md` 的 A1–A10 仍需执行。
- 示例不修改生产 `config.go`，参数掉电不保存。

## 分层排障与调参流程

推荐按三层由浅入深验收，避免整车联调时多故障叠加：

1. **L1 单外设电气冒烟**：`oled_demo` → `bluetooth` → `ps2` → `line` → `encoder` → `sonar` → `servo` → `mpu6050`。
2. **L2 系统可靠性与极性标定**：`watchdog_dma`（验证 IWDG 硬件看门狗 + 100ms OLED DMA 强断 + 超声三点中值滤波）→ `motor_calib`（TB6612 极性与死区）→ `manual_motor_sonar`。
3. **L3 闭环 PID 自动调参**：
   - 无上位机时烧录 `speed_pid_tune` 做板端离线扫描；
   - 烧录正式固件（`akeman`/`arcade`/`follow`）后，优先使用上位机联动自动调参：
     `python3 host/desktop/autotune.py --port /dev/rfcomm0`（可先用 `--simulate` 离线预演）。
