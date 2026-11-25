# examples/servo_ps2 — PS2 控转向 + 声呐云台

用手柄实机标定 PCA9685：LX → 转向 ch0，RY → 声呐云台 ch15。
与 `manual_ps2` / `motor` / `sonar` 示例摇杆约定一致；○ / START 回中。不驱动电机。

## 接线

- PS2：CLK/SEL/CMD/DAT = PA5/PA4/PA3/PA2（DAT 上拉）
- PCA9685：I2C1 PB6/PB7 @ 0x40；ch0 转向、ch15 云台
- OLED（状态）：同总线 0x3C
- UART1 115200；LED PC13

## 烧录

```bash
tinygo flash -target=bluepill ./firmware/examples/servo_ps2
# 或
./scripts/flash.sh ./firmware/examples/servo_ps2
```

## 判据

- 手柄握手成功；推 LX 看前轮，推 RY 看云台；○/START 回中。
- OLED 显示 `LX/us` 与 `RY/ang`；串口周期性打同样信息。
- 舵机堵转发热：立即断电，检查机械端点；舵机 5V 独立供电并共地。
