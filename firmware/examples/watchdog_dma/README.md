# watchdog_dma — IWDG 硬件看门狗 + OLED DMA 看门狗 + 超声中值滤波联调示例

本示例用于在烧录正式生产固件前，单独验证三项系统可靠性机制：

1. **STM32F103 IWDG 硬件看门狗（`board.EnableWatchdog(1000)`）**：正常运行时 10ms 主循环持续喂狗，LED 每 500ms 闪烁、串口每秒打印 `[watchdog_dma] alive`。
2. **OLED 整帧 DMA 100ms 强断恢复（`apprun.DisplayRunner`）**：确保屏幕持续刷新且不会卡死 I2C1。
3. **HC-SR04 三点中值滤波（`apprun.SonarFilter`）**：滤除单帧毛刺回波并实时显示在 OLED 第 2 行。

## 烧录与验证

```bash
./scripts/flash.sh ./firmware/examples/watchdog_dma
python3 -m serial.tools.miniterm /dev/ttyUSB0 115200
```

如需验证看门狗复位生效，将 `main.go` 中 `const simulateHang = true` 重烧，运行 3 秒后主循环故意死循环，约 1 秒后 MCU 应自动复位并重新打印 `[watchdog_dma] boot`。
