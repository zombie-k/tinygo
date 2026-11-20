# 07 — OLED DMA + 双缓冲方案（新实现）

## 交付

| 路径 | 说明 |
|------|------|
| `pkg/oleddma/` | 可复用驱动：双帧缓冲、FlushAsync/Flush、5×7 字 |
| `examples/oleddma/` | bluepill 演示 + UART 计时 |
| `pkg/oleddma/README.md` | 用法与总线注意 |

## 相对旧代码的修正

| 旧 `sensor/display/oled.go` | 新 `pkg/oleddma` |
|----------------------------|-----------------|
| 命令与数据混 DMA | 命令阻塞 `0x00`；DMA 仅 `0x40+pix` |
| 固定 NDTR/TODO | `1+1024` 明确 |
| go:export 裸 ISR | `interrupt.New(DMA1_Channel6)` |
| 未接入任何入口 | 示例可 `tinygo build/flash` |

## 验证

```bash
tinygo build -target=bluepill -o /tmp/oleddma_ex.elf ./examples/oleddma  # exit 0
```

上板后 UART 应看到 `kick=` 微秒级（启动 DMA 的 CPU 时间），远小于整帧阻塞传输。

## 未自动改两车入口

共用 I2C1（OLED+PCA9685[+MPU]）需仲裁；待用户确认后再把 `pkg/display` 换为 `oleddma`。
