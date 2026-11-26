# examples/manual_motor_sonar — 电机 + 超声 + 编码闭环

`manual_ps2` 加上 HC-SR04，再加上 follow 的正交解码和速度环。测距用
`sonar.Register` / `EnableIRQ` / 周期 `Trigger`+`TryRead`。编码器是左轮
TIM3（PA6/PA7）、右轮 TIM2（PA1/PA0）。速度环参数与
`firmware/app/follow/config.go` 的 `Speed` 相同，每 50ms 用增量更新 PWM。

| 输入 | 作用 |
|------|------|
| ↑/↓（或 LY） | 油门 → ArcadeMix |
| ←/→（或 LX） | 转向舵机 ch0 + ArcadeMix 差速 |
| RY | 声呐云台 ch15（0..180°） |
| START | 解锁电机 |
| ○ / SELECT | 上锁 Stop + 舵机回中 |
| × | 刹车 |

## 接线

- 电机：PB8/PB9 PWM，AIN/BIN 见 `board.Akeman`
- 超声：Trig=PB10，Echo=PB11
- 编码器：左 TIM3 PA6/PA7，右 TIM2 PA1/PA0
- PCA9685：I2C1 PB6/PB7 @ 0x40；ch0 转向、ch15 云台
- PS2：PA5/PA4/PA3/PA2；OLED 0x3C
- 须 TIM1 节拍补丁；舵机 5V 独立供电并共地

## 烧录

```bash
tinygo flash -target=bluepill ./firmware/examples/manual_motor_sonar
```

## 判据

架起车轮。上电后灯应持续翻转，OLED 出现 `mm=`。START 后给油门。屏幕上的 `P` 是速度环算出的 PWM，不是摇杆直通。

- 灯继续翻转，松杆或 ○ 后轮子停：编码器和这套 PID 没有把主循环占死。follow 的卡死还在这组之外。
- 屏幕变成 `STALL` 且灯仍在翻：速度环判了堵转并停车，主循环还在。
- 灯停住，轮子按最后一次 PWM 一直转：主循环停在闭环输出之后。这次加上的正交解码或速度环就是还要查的部分。
