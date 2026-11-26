# firmware/app/follow

行人跟随的差速固件。组装现有的 TB6612、超声、红外、PS2 和 PCA9685，不替换 `akeman`、`arcade`、`tt`。

云台俯仰在 PCA9685 通道 0，水平通道 2 锁在中位，超声舵机通道 1 锁在正前方。前进门控在本目录的 `gate.go`，不改 `firmware/control/link.go`。OLED 0x3C 显示模式、武装、声呐和俯仰；PC13 在主循环里每 500ms 翻转一次。

```bash
go test ./firmware/app/follow/ -count=1
./scripts/flash.sh ./firmware/app/follow
```

说明见 [`docs/person-follow.md`](../../../docs/person-follow.md)。

## 烧录

follow 使用 **6K 主栈**（`targets/bluepill-follow.json`）。默认 bluepill 仅 2K，Link+速度环+协议时主栈不足会 HardFault，表现为 LED 停、PWM 保持。

```bash
./scripts/flash.sh ./firmware/app/follow
```

协议遥测/RSP 经 `uartWriteBounded` 发送（不等 USART TC）。启动日志仍走 `uart.Write`。

`HasSonarServoPWM=false` 时跳过 PCA9685 ch1（板上未接超声舵机）；HC-SR04 仍用 GPIO。