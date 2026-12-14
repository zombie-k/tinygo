# examples/oled_demo — 轻量三阶段冒烟

对齐主仓 `examples/oled`：纯刷 → 持续刷 → 每 8 帧 `RunControl` 抢占再恢复。

全面回归（断言更多）见 `examples/oled`。

## 接线

| 功能 | 引脚 |
|------|------|
| OLED I2C1 SCL/SDA | PB6 / PB7，地址 0x3C |
| UART1 | 115200 |
| LED | PC13 |

## 烧录

```bash
./scripts/flash.sh ./firmware/examples/oled_demo
```

## 预期

1. phase1：屏上 `n=` 跳动，UART `p1 … flush=true`
2. phase2：离开 phase1 文案，继续跳动
3. phase3：多数帧完整；偶发 preempt 后 `recovered`，数字不卡住
