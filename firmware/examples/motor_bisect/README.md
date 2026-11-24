# motor_bisect — 逐项排除电机卡死因子

基线：`examples/motor` 已确认 OK（`driver/motor`、1kHz、±50%、Sleep、无 OLED）。

每次只改 `main.go` 里的 `const mode`，烧录后看能否**持续正反转 + LED 心跳**。

| mode | 相对基线唯一变化 | 若 FAIL 则指向 |
|------|------------------|----------------|
| 0 | 无（基线，应 OK） | 环境/供电异常 |
| 1 | 仅 20kHz | PWM 频率 |
| 2 | 仅 ±15% 占空比 | 低占空比/启动转矩 |
| 3 | 仅 `time.Now` 等待 | `time.Now` 路径 |
| 4 | 仅加 OLED `Flush` | OLED/I2C DMA |
| 5 | 20kHz + ±15% + Now + OLED | 旧失败组合对照 |

建议顺序：`0 → 1 → 2 → 3 → 4`，最后可选 `5`。

```bash
# 改 const mode 后：
tinygo flash -target=bluepill ./firmware/examples/motor_bisect
```

把每个 mode 的 OK/FAIL（以及 FAIL 时串口最后一行）记下来即可定位。
