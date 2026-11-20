# pkg/oleddma — SSD1306 DMA + 双缓冲

## 为何重做

`sensor/display/oled.go` 把命令与 `0x40` 数据混进同一 DMA 流，且未接入正式固件。  
本包按「**命令阻塞 / 像素 DMA**」正确时序实现，并提供真双缓冲。

## 时序

1. 绘制到 `frames[drawIdx].pix`
2. `FlushAsync`：交换缓冲 → `writeCmd` 设整屏窗口（`0x00` 控制字节）→ DMA 发送 `0x40||pix`（1025 字节）
3. DMA1 Ch6 TC 中断：关 DMAEN → 等 BTF → STOP → `busy=0`
4. CPU 可立刻在新 `drawIdx` 上画下一帧

## 用法

```go
oled := oleddma.New(machine.I2C1, 0x3C)
oled.Init()
oled.Clear()
oled.ShowLine(0, "hello")
oled.FlushAsync() // 非阻塞；失败表示上帧未完
// ... 其它工作 ...
oled.WaitIdle()   // 若接下来要访问同总线的 PCA9685/MPU，必须先等
```

演示：`examples/oleddma`

```bash
tinygo build -target=bluepill -o /tmp/oleddma.elf ./examples/oleddma
tinygo flash -target=bluepill ./examples/oleddma
```

## 与小车固件

两车当前仍用 `pkg/display`（稳妥）。接入 `oleddma` 前需保证：刷屏 DMA 期间 **不要** 访问同 I2C 上的 PCA9685/MPU，或加总线锁。
