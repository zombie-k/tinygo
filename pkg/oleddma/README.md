# pkg/oleddma — SSD1306 DMA + 双缓冲（显示最低优先级）

## 优先级

| 级别 | 谁 | API |
|------|----|-----|
| 高 | 舵机、MPU、其它控制 I2C | `i2cbus.RunControl` / `Run`（**抢占** OLED DMA） |
| 低 | OLED 刷屏 | `FlushAsync`（`TryLock`；抢不到就本帧不刷） |

控制要总线时：**中止**当前刷屏（可能花一帧），立刻发舵机/MPU。显示为调试 UI，可丢帧。

## 主循环

```go
// 高优先级：需要时直接上总线（会 Abort 未完成的 OLED DMA）
i2cbus.RunControl(func() {
    servos.SetPhased(...)
    yaw, ... = mpu.Update()
})

// 非 I2C：与（未被抢占的）OLED DMA 重叠
driver.SetSpeed(...)
ps2.ReadGamepad(...)

// 低优先级：总线空才踢 DMA
oled.Clear()
oled.ShowLine(0, "...")
oled.FlushAsync() // false = 本帧让路给控制
```

## 验证

```bash
tinygo flash -target=bluepill ./examples/oleddma
```
