# firmware/drivers/oled

**先读字节与时序原理：** [`PROTOCOL.md`](./PROTOCOL.md)

源码里对每个魔法数字（`0x00`/`0x40`/`0x21`/`0x78`…）也有中文注释。

## 文件

| 文件 | 内容 |
|------|------|
| `PROTOCOL.md` | 控制字节、显存、Init 命令、DMA 时序（原理总览） |
| `device.go` | 双缓冲、画点、命令封装、Flush |
| `flush_stm32f103.go` | DMA1 Ch6 + I2C 地址阶段 + TC 中断 STOP |
| `abort_stm32f103.go` | 控制抢占：掐断 DMA |
| `../i2cbus` | 总线锁与优先级 |

## 最小用法

```go
oled := oled.New(machine.I2C1, 0x3C)
oled.Init()
i2cbus.RunControl(func() { /* 舵机/MPU */ })
oled.Clear()
oled.ShowLine(0, "hi")
oled.FlushAsync()
```
