# motor_bisect — 逐项排除电机卡死因子

基线：`examples/motor`（`driver/motor`、Sleep、无 OLED）。

每次只改 `main.go` 里的 `const mode`，烧录后看能否**持续正反转 + LED 心跳**。

| mode | 相对基线唯一变化 | 若 FAIL 则指向 |
|------|------------------|----------------|
| 0 | 无（基线，应 OK） | 环境/供电异常 |
| 1 | 仅 20kHz | PWM 频率（见下方勘误） |
| 2 | 仅 ±15% 占空比 | 低占空比/启动转矩 |
| 3 | 仅 `time.Now` 等待 | `time.Now` 路径 |
| 4 | 仅加 OLED `Flush` | OLED/I2C DMA |
| 5 | 20kHz + ±15% + Now + OLED | 组合对照 |

```bash
tinygo flash -target=bluepill ./firmware/examples/motor_bisect
```

## 板测结果与勘误（2026-11-24）

| mode | 结果 | 当时结论 |
|------|------|----------|
| 0 | OK（1kHz） | 基线稳定 |
| 1 | **FAIL** | 误判为「20kHz 本身有问题」 |
| 5 | **FAIL** | 同上 |

**真正根因**：TinyGo STM32F103 默认用 **TIM4** 做 `time.Sleep` 节拍（10ms wrap）；
本板电机 PWM 也占用 TIM4（PB8/PB9）。`motor.Configure` 改写 ARR/PSC 后，
节拍周期变成 PWM 周期——1kHz 时 Sleep≈10×偏短，20kHz 时更严重，看起来像卡死。

**修复**：`scripts/patch-tinygo-f103-tick.sh` 把节拍改到空闲 **TIM1**（编码器用
TIM2/TIM3，电机用 TIM4）。打补丁后应可恢复 **20kHz** 默认；用秒表核对
`Sleep(5s)` 是否真约 5 秒。
