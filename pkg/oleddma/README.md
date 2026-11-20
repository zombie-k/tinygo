# pkg/oleddma — SSD1306 DMA + 双缓冲

## 性能模型（纠正）

| | 阻塞 `pkg/display` | DMA `pkg/oleddma` |
|--|-------------------|-------------------|
| 刷屏时 CPU | 卡在 I2C Tx | **空闲**，可跑电机/PS2/超声波 |
| 刷屏时 I2C 总线 | 被 OLED 占用 | 同样被 OLED 占用（物理限制） |
| 舵机 / MPU | 刷完再访问 | `i2cbus.Run(...)` **排队短等**后访问 |

**不是**「刷屏时不能动舵机」。舵机与 OLED 本来就不能在同一微秒抢总线；DMA 方案用 `pkg/i2cbus` 串行化 I2C，同时让 **非 I2C 工作与刷屏重叠**。

## 推荐主循环（小车）

```go
// 1) 短 I2C：若上帧 OLED DMA 未完会自旋很短时间再发
i2cbus.Run(func() {
    servos.SetPhased(...)
    mpu.Update()
})

// 2) 非 I2C：与 OLED DMA 时间重叠 ← 相对阻塞刷屏的真正收益
driver.SetSpeed(...)
ps2.ReadGamepad(...)
dist = ultrasonic.GetDistance()

// 3) 画 UI 并踢 DMA（立即返回）
oled.Clear()
oled.ShowLine(0, "...")
oled.FlushAsync()
```

## API

- `FlushAsync()` — 持 `i2cbus` 锁启动 DMA，完成后中断里 `Unlock`
- `Flush()` — 等到传完
- `i2cbus.Run` / `TryRun` — 舵机、MPU、其它 I2C 从机

## 演示

```bash
tinygo flash -target=bluepill ./examples/oleddma
```
