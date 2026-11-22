# 07 — OLED DMA：显示最低优先级

## 优先级原则

**舵机 / MPU（控制）> OLED（显示）。**

| 路径 | 行为 |
|------|------|
| `i2cbus.RunControl` | 若 OLED DMA 进行中 → `AbortDMA` 停传输并释锁 → 立即执行控制 |
| `oled.FlushAsync` | 仅 `TryLock`；锁被控制占用则本帧不刷 |

花一帧屏可接受；控制延迟不可被整帧刷屏拖住。

## 相对「只排队短等」的改进

上一版控制会自旋等 OLED DMA 传完（最多数 ms）。  
现版控制**抢占**显示，延迟接近一次短 I2C 事务。

## 包

- `pkg/i2cbus` — `RunControl` + `SetDisplayPreempt`
- `pkg/oleddma` — `AbortDMA`、`FlushAsync`（低优先级）

## 验证

`tinygo build -target=bluepill ./examples/oleddma`
