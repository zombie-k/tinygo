# examples/oleddma — DMA OLED 板级调用测试

驱动真相来源：`pkg/oleddma` + `pkg/i2cbus`（**不在** `tinygo-car`）。

## 接线

| 信号 | 引脚 |
|------|------|
| I2C1 SCL / SDA | PB6 / PB7 |
| SSD1306 地址 | 0x3C |
| UART1 | PA9/PA10 @ 115200 |
| LED | PC13（BluePill） |

## 构建 / 烧录

本机若设置了 OpenCV 的 `CGO_CPPFLAGS`（含 `-I/usr/include`），会破坏 TinyGo 的 picolibc 头文件搜索，需先清除：

```bash
cd /home/kekys/github/tinygo

env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u CGO_CXXFLAGS -u PKG_CONFIG_PATH \
  -u CPATH -u C_INCLUDE_PATH \
  tinygo build -target=bluepill -o /tmp/oleddma.elf ./examples/oleddma

# 烧录（SWD / 默认 probe）
env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u PKG_CONFIG_PATH \
  tinygo flash -target=bluepill ./examples/oleddma
```

串口监视：

```bash
# 任选其一
picocom -b 115200 /dev/ttyUSB0
# 或
screen /dev/ttyUSB0 115200
```

## 预期现象

1. **上电 ~200ms 后**：OLED 先黑屏（`Init` 阻塞 Flush），UART 打印  
   `oleddma: I2C1+DMA+dblbuf; control>display`
2. **阶段 1（约 2s）**：屏上滚动 `oleddma demo` / `phase1 count` / `n=…`；LED 闪烁；UART `p1 n=… flush=true`
3. **阶段 2（持续）**：屏上 `OLED low prio` + 计数 + `preempts=…`；UART `p2 … ctrlUs=… preempts=…`  
   - `FlushAsync` 后立刻 `i2cbus.RunControl` 会 Abort 未完成的 DMA（控制优先）  
   - `preempts` 应随时间增长；偶发 `flush=false`（总线忙丢帧）属正常

## 测什么

- I2C1 400kHz + SSD1306 Init/刷屏  
- 双缓冲：`FlushAsync` 后可继续画下一帧  
- `FlushAsync` 非阻塞 + `Busy`  
- LED / UART 心跳  
- `i2cbus.RunControl` 抢占显示（`SetDisplayPreempt(AbortDMA)`）
