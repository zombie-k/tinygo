# firmware/app/follow

行人跟随的差速固件。组装现有的 TB6612、超声、红外、PS2 和 PCA9685，不替换 `akeman`、`arcade`、`tt`。

云台俯仰在 PCA9685 通道 3，水平在通道 2（倒装反相），超声舵机在通道 1（Armed Manual 支持 PS2 右摇杆 RY，Link/未武装支持 `CMD_SONAR_SET_SERVO` / `CMD_SONAR_SET_PULSE`）。Offboard 前向防撞门控统一收口在 `firmware/control/link.go`（`cfg.OffboardObstacleGate=true`，含 30mm 滞回与 `FLAG_BRAKE`）。OLED 0x3C 显示模式、武装、声呐与云台角度；PC13 在主循环里每 500ms 翻转一次。

```bash
go test ./firmware/app/follow/ -count=1
./scripts/flash.sh ./firmware/app/follow
```

说明见 [`docs/person-follow.md`](../../../docs/person-follow.md)。

## 烧录

follow 与其他三套固件统一使用 **4K 主栈**（`targets/bluepill-4k.json`）。默认 bluepill 仅 2K，Link+速度环+协议时主栈不足会 HardFault，表现为 LED 停、PWM 保持。

```bash
./scripts/flash.sh ./firmware/app/follow
```

协议遥测/RSP 经 `apprun.WriteFrame`（有界 TXE 写出，不等 USART TC）发送。启动日志仍走 `uart.Write`。

`HasSonarServoPWM=true` 时驱动 PCA9685 `sonarChannel`（默认 ch1）；设为 `false` 时仅跳过超声舵机 PWM 写，HC-SR04 仍用 GPIO。