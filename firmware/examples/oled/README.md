# examples/oled — DMA OLED 板级回归

驱动：`firmware/drivers/oled` + `firmware/drivers/i2cbus`。

在主仓 `examples/oled` 三阶段（纯刷 / 持续刷 / RunControl 抢占）基础上，补了文字行、像素、Busy 丢帧、占锁失败等断言，用来抓回归。

## 接线

| 功能 | 引脚 |
|------|------|
| OLED I2C1 SCL/SDA | PB6 / PB7，地址 0x3C |
| UART1 | 115200 |
| LED | PC13 |

## 烧录

```bash
./firmware/examples/oled/flash.sh
# 或
./scripts/flash.sh ./firmware/examples/oled
```

## 阶段与预期

| 阶段 | 测什么 | 预期 |
|------|--------|------|
| 0 Init | RecoverI2C + Init | 黑屏闪一下；UART `init OK` |
| 1 Flush | 同步 `Flush` | 屏上 `n=` 跳动；结束后不 Busy |
| 2 AsyncIdle | `FlushAsync`+`WaitIdle` | 每次 flush=1；结束后不 Busy |
| 3 RowsBytes | 8 行 + `ShowLineBytes` + 超长截断 | 满屏 8 行；非法 row 不崩 |
| 4 Pixels | 边框 / 对角 / 棋盘 / 越界裁剪 | 几何可见；不硬 fault |
| 5 BusyDrop | Busy 时二次 `FlushAsync` | 必须返回 false |
| 6 LockFail | `RunControl` 持锁时刷屏 | `FlushAsync` false；释放后 `Flush` OK |
| 7 Preempt | 每 8 帧 Abort + 恢复 `Flush` | 数字继续涨，不卡在旧帧（旧 bug） |
| 8 Live | 挂机循环 | UART 周期性 `p8 n=…` |

任一步断言失败：UART 打 `FAIL: …`，OLED 显示 FAIL，LED 快闪。
