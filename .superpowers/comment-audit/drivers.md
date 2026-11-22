# drivers 注释补全报告

## 状态

- 状态：完成。
- 范围：`firmware/internal/drivers/` 下全部 17 个 `.go` 文件（12 个实现文件 + 5 个测试文件）。
- 约束：只改注释；用 Go scanner 对比 HEAD 与工作区的非注释 token 流，17 个文件全部 identical（代码、常量、签名、测试断言均未变）。
- 提交：`docs(drivers): 补全中文硬件原理与代码逻辑注释`。

## 覆盖文件

| 文件 | 注释重点 |
|------|----------|
| `motor/l298n.go` | L298N 方向表（正/负/0=滑行）、`duty=|speed|*Top/100`、`-1` 合法非哨兵、`Top()` 构造时缓存、四路周期常量 |
| `tracking/track.go` | 五路上拉输入、`Read()` 只返回原始电平（低有效取反在应用层）、无误差计算、`GetPinState` 格式 |
| `ultrasonic/hcsr04.go` | Trig 2 µs 低 + 10 µs 高、Echo 双沿中断、DWT 周期差、500 cycles 毛刺过滤、`Take()` 原子消费、`pulse_ns*1715/10^7` mm |
| `encoder/hardware.go` | TIM1–4 编码器模式 3（4 倍频）、CCMR1=0xF1F1 滤波、ARR=0xFFFF、`Get()` int16 环绕差、`GetTotal()` 累加、RCC 时钟位 |
| `mpu6050/mpu6050.go` | 地址 0x68/默认量程、14 字节突发读、µg 与 µ°/s 换算、256 次零偏、1.5 °/s 死区、yaw 1e-6° 与 int64、首帧不积分、Healthy 语义 |
| `dwt/dwt.go` | DEMCR.TRCENA/CYCCNTENA、自检重试、cycles↔ns/µs、DelayNs/DelayUs、无符号回绕差值、LAR 地址如实说明 |
| `ps2/playstation.go` | 软件 SPI 位时序（20/20/16 µs）、LSB first、0x42 快读、0x43/0x44/0x45/0x4D/0x4F 慢配置、坏包保状态、±90 摇杆映射与 (118,138) 死区 |
| `ps2/buttons/buttons.go` | 低有效解码、`valid` 门控、首包为边沿基线、`Pressed` 的“变化且当前按下”条件 |
| `oled/device.go` | SSD1306 page 寻址、0x00/0x40 控制字节、每页 4B+129B=133B 两笔事务、dirty 成功后才清、Init 序列逐组说明、I2C fake 接口 |
| `oled/fb/fb.go` | 1024B 显存 `page*128+x`/`bit y&7`、5x7 字模与 6px 步进、裁剪、仅内容变化才标脏、`ShowLineBytes` 零分配、Page 为视图 |
| `oled/fb/font.go` | 95 个 5x7 字形、每列 bit0 在上、复制来源与保持纯包的原因 |
| `servo/servo.go` | PCA9685 12-bit/20 ms、`tick=µs*4096/20000`、0.5–2.5 ms 夹取、通道 0..15、SetAngle 0..180、SetFromStick ±100、int64 防御性说明 |
| 测试文件 5 个 | 每个测试组/非显然断言 1 行中文说明验证行为；测试名保持英文 |

## 公式与时序清单

- **L298N**：`speed>0: IN1=1,IN2=0`；`speed<0: IN1=0,IN2=1`；`speed=0: IN1=IN2=0`（滑行）。`duty=|speed|*Top/100`，Top 为 `pwmDevice.Top()` 构造时缓存；PWM 固定 100 Hz（10 ms）。
- **HC-SR04**：Trig 低 2 µs → 高 10 µs → 低；Echo 上升沿存 `startCycle`，下降沿 `diff=now-start`；`diff>500 cycles` 才发布；`pulseNs=cycles*1e9/freq`；`mm=pulseNs*1715/10^7`（343 m/s 往返除 2），int64 乘法防溢出。
- **MPU6050**：I²C 0x68，`PWR_MGMT_1=0x00`（内部 8 MHz、唤醒）；默认 ±2 g / ±250 °/s；14 字节突发读 0x3B..0x48。
  - 加速度：`raw*15625/256` µg（等价 `raw*1000/16384` mg，16384 LSB/g）。
  - 陀螺：`raw*15625/2048*1000` µ°/s（7629.39 µ°/s per LSB，对应 131.072 LSB/(°/s)）；先除后乘避免 int32 溢出。
  - 零偏：`Calibrate` 取 256 个成功样本的 int64 均值；死区 `|rot|<1_500_000 µ°/s`（1.5 °/s）。
  - yaw：`acc += rot(µ°/s)/1000 * sign * dt(ms)`，单位 `(m°/s)*ms = 1e-6°`；int64；首次 Update `dt=0`；单步 `dt` 上限 2000 ms；输出 `acc/1e6` 整度、`acc/1e4` 0.01°。
- **编码器**：TIM1–4，`SMCR=0x0003`（模式 3，A/B 双边沿 4 倍频），`CCMR1=0xF1F1`（IC1←TI1、IC2←TI2，f_DTS/32、8 次一致滤波），`ARR=0xFFFF`；`Get()` 用 `int16(current-last)` 得到环绕正确的小增量，再累加到 int32 `total`。
- **PS2**：CLK 高时建立 CMD，CLK 低 20 µs 后采样 DAT，CLK 高 20 µs；字节间/ATT 后 16 µs；包间 `readDelayMs*1000 µs`；LSB first。
  - 快读：9 字节 `0x42` 包，压力模式（回复字节 1=0x79）再读 12 字节；仅校验 `byte1&0xF0==0x70`，坏包不更新按键并把间隔增至最多 10 ms。
  - 配置序列：`0x43` 进入、`0x45` 查类型、`0x44` 模拟模式、可选 `0x4D` 震动与 `0x4F` 压力、`0x43` 退出（0x5A 魔数）；最多 11 轮。
  - 摇杆：原始 0..255，中心 128，`(118,138)` 死区，`(raw-128)*90/128`，实际范围 -90..+89。
- **DWT**：`DEMCR |= 1<<24`、`DWT_CTRL=1`、`CYCCNT=0` 后重启；自检 10 次 × 5000 nop；72 MHz 时 1 tick≈13.9 ns、32 位约 59.65 s 回绕；`cycles*1e9/freq` 用 uint64。
- **OLED**：`pageCommandLen=4`（0x00,0xB0|page,0x00,0x10）+ `pageDataLen=129`（0x40+128）=133 B/页；400 kHz 约 3.3 ms；dirty 仅在命令与数据两笔都成功后 `ClearDirty`。
- **fb**：1024 B；`i=page*128+x`，`mask=1<<(y&7)`；ShowLine 每字符 5 列 + 1 列间隔 = 6 px；只在实际位变化时标脏。
- **servo**：20 ms 帧、4096 tick；`tick=(pulseNs/1000)*4096/20000`，先夹 500000..2500000 ns；0.5 ms→102、1.5 ms→307、2.5 ms→512（向下取整）；1 tick≈4.88 µs。
  - `SetAngle`：`500000 + 2000000*angle/180` ns。
  - `SetFromStick`：`500000 + 2000000*(stick+100)/200` ns。

## 发现的问题（未修改）

1. `motor.NewL298N` 忽略 `pwmDevice.Channel` 的错误：若 enA/enB 不支持 PWM，会静默拿到通道 0 并驱动错误通道。已在注释中提示调用方保证引脚能力。
2. `motor` 构造固定 `Period100Hz`，但包内同时导出 1 kHz/10 kHz/20 kHz 常量；当前入口无法选用，属遗留配置项。
3. `tracking.NewTracker` 少于 5 个引脚时，空槽位保持 `machine.Pin` 零值，`Read()` 仍会对未配置引脚调用 `Get()`；建议调用方始终传满 5 路或后续加有效性标记。
4. `ultrasonic.startCycle` 在主循环 `Trigger` 与 Echo ISR 之间无原子保护；竞态最多丢掉一次半程测量，不会产生错误距离（已按事实注释）。
5. `ultrasonic` 没有 Echo 超时回收：若 Echo 一直不下降，`startCycle` 会保留到下一次 `Trigger` 清零；不会误报距离，但该次测量丢失。
6. `ultrasonic.Register` 在 `dwt.Enable()` 失败时静默不挂中断，接口无返回值，上层无法区分“未接传感器”和“时基不可用”。
7. `encoder.NewHardwareEncoder` 的 `pinA/pinB` 只配置为上拉输入，不校验其是否对应所选定时器的 CH1/CH2；接错引脚会静默读到错误计数。
8. `encoder.GetTotal` 为 int32，长时间运行可能回绕；按 4 倍频计数，具体里程取决于编码器线数。
9. `mpu6050.yawDegrees` / `GetYawCentiDeg` 把 int64 累加器窄化为 int32，累计约 ±2147° 后输出溢出；长时间运行需周期性 `ResetYaw`。
10. `mpu6050.ResetYaw` 不清 `lastTime`，重置后第一次 `Update` 仍会按上次采样到当时的间隔积分（上限 2 s），可能带入重置前的转动。
11. `mpu6050.configure` 不写量程寄存器，换算常数硬编码默认 ±2 g/±250 °/s；若以后改量程必须同步改 `readSample`。
12. `ps2.GetControllerType` 的映射与上方 `DS2_*` 常量不一致：函数把 `0x01` 显示为 GuitarHero、`0x0C` 显示为 DualShock，而常量定义 `DS2_DualShock=0x01`、`DS2_GuitarHero=0x02`，且没有 `0x0C`。对照 Arduino-PS2X，`0x01`/`0x0C` 的名称疑似互换；已在函数注释中提示不要混用两套编码。
13. `ps2.ReadGamepadFast` 只校验回复字节 1 的高半字节，未校验首字节及其他字段；落在 `0x7x` 的噪声包可能被接受。
14. `ps2.NewPlayStation` 的 10 ms 稳定等待依赖 `dwt.DelayUs`；DWT 启用失败时该等待立即返回，手柄可能尚未上电稳定。
15. `dwt` 中的 `dwtLar=0xE000FB00` 不是标准 DWT_LAR（正确地址为 `0xE0001FB0`），是从旧代码继承的解锁尝试；F103 的 Cortex-M3 默认未锁 DWT，该写入通常无效但也不影响计数。已如实注释，未改动。
16. `dwt.MicrosToCycles` 用 uint32 乘 `cyclesPerMicros`，`us` 接近 59.65 s 时会溢出；`DelayNs` 的 `NanosToCycles` 同样会截断。延时接口只适合短脉冲（本仓库为 µs 级）。
17. `dwt.enabled` 与频率缓存没有同步保护；应在并发使用前完成一次 `Enable()`（当前均为启动期单线程调用）。
18. `servo.pulseToTick` 先截断到 µs 再量化到 4.88 µs tick：0.5 ms 输出 102 tick≈498 µs，1.5 ms 输出 307 tick≈1499 µs，存在约 1 tick 的量化误差；测试已固定该行为。
19. `oled.FlushPage` 不检查 dirty，调用方若误用会重复发送未变化页；当前驱动由上层按 dirty 选择页面。
20. `oled.Init` 失败时不会回滚已发送的命令，面板可能半初始化；已在文档注释中说明由调用方决定重试或无显示运行。

## 验证结果

- `gofmt -l firmware/internal/drivers` → 无输出。
- 代码未变校验：用 Go scanner 对比 HEAD 与工作区每个文件的非注释 token 流，17 个文件全部 identical。
- 导出标识符文档检查：AST 扫描 12 个实现文件，无缺少文档注释的导出函数/类型/常量组。
- `go test -count=1 ./firmware/internal/drivers/oled ./firmware/internal/drivers/oled/fb ./firmware/internal/drivers/servo ./firmware/internal/drivers/mpu6050 ./firmware/internal/drivers/ps2/buttons` → 5 个包全部 `ok`。
- `tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman` → 成功，code 32372 / data 1796 / bss 2520，flash 34168 / ram 4316。
- `tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade` → 成功，code 59436 / data 3500 / bss 2560，flash 62936 / ram 6060。
