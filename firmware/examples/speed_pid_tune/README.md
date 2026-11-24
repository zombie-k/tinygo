# speed_pid_tune — 速度环自动标定

架起车轮后烧录。例程自动测 `EncoderSign` / `MaxPulses` / `MinPWM`，再扫描
`Kp`、`Ki`，串口输出可粘贴的 `SpeedConfig`。原理与手工步骤见
[`docs/speed-pid-tuning.md`](../../../docs/speed-pid-tuning.md)。

```bash
tinygo flash -target=bluepill ./firmware/examples/speed_pid_tune
```

接 UART1 115200 看 `CSV` 与最终配置块；OLED 显示当前阶段。

极性若已知，可先改 `main.go` 顶部 `motorCalib`，避免开环方向反了。
