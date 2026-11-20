# 07 — OLED DMA + 双缓冲 + I2C 仲裁

## 用户批评与纠正

先前「刷屏期间不要动舵机/MPU」的表述是**本末倒置**：  
那会把 DMA 说成牺牲执行器实时性。正确目标是：

1. **CPU 高效**：刷屏不阻塞电机/PS2/超声波；  
2. **舵机/MPU 仍每周期可更新**：经 `i2cbus` 与 OLED **串行**上总线（短等），不是禁止。

I2C 单主总线物理上不能两笔事务并行——阻塞刷屏时也一样独占总线；DMA 只解放 CPU。

## 组件

| 包 | 职责 |
|----|------|
| `pkg/oleddma` | 双缓冲 + DMA1 Ch6 刷 SSD1306 |
| `pkg/i2cbus` | CAS 总线锁；`Run`/`TryRun` 给舵机/MPU |
| `examples/oleddma` | 演示：I2C 临界区 → 非 I2C 工作 → FlushAsync |

## 主循环契约

```
i2cbus.Run(舵机+MPU)     // 等 OLED DMA 收尾（若有）再发短事务
非 I2C 控制               // 与 DMA 时间重叠
oled.FlushAsync()         // 持锁踢 DMA，ISR 里 Unlock
```

## 验证

```bash
tinygo build -target=bluepill -o /tmp/oleddma_ex.elf ./examples/oleddma
```
