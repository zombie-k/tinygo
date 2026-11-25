# examples/manual_ps2 — 手动模式合并例程

合并 `motor`（TB6612+PS2）与 `servo_ps2`（转向/云台），映射对齐
`firmware/control/manual.go`。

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
- PCA9685：I2C1 PB6/PB7 @ 0x40；**ch0 转向、ch15 云台**（同 `servo_ps2`）
- PS2：PA5/PA4/PA3/PA2；OLED 0x3C
- 须 TIM1 节拍补丁；舵机 5V 独立供电并共地

## 烧录

```bash
tinygo flash -target=bluepill ./firmware/examples/manual_ps2
```

## 判据

- **架起车轮**。START 后 RY 前进、LX 打方向、LY 摆云台。
- ○/SELECT 停车并回中；失联自动 Stop。
- OLED / 串口周期性打 thr/turn/L/R/ang。
