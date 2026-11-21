# examples/oleddma — DMA OLED 板级调用测试

驱动真相来源：`pkg/oleddma` + `pkg/i2cbus`（**不在** `tinygo-car`）。

## 接线

| 信号 | 引脚 |
|------|------|
| I2C1 SCL / SDA | PB6 / PB7 |
| SSD1306 地址 | 0x3C |
| UART1 | PA9/PA10 @ 115200 |
| LED | PC13（BluePill） |

## 这不是 CGO 依赖（为何 0.39 好、0.44 挂）

固件 / `pkg/oleddma` **不用 CGO**。TinyGo 会用自带 clang + picolibc 编译几份 runtime 小 C（如 `device/arm/interrupts.c`）。

你 shell 里长期有 OpenCV 用的：

```bash
echo "$CGO_CPPFLAGS"
# -I/usr/include -I/usr/local/include -I/usr/local/include/opencv4
```

| 版本 | 行为 |
|------|------|
| **0.39** | 基本不把 `CGO_CPPFLAGS` 灌进目标板 runtime 的 C 编译 → 无感 |
| **0.44** | 为对齐 `go` 命令，开始读取并传递 `CGO_CPPFLAGS` / `CGO_CFLAGS`（changelog #5976/#6022）→ **连 stdlib 的 C 也被加上 `-I/usr/include`** → 误用宿主头文件 → `gnu/stubs.h` 找不到 |

上游也确认这是回归/设计漏洞：[tinygo#6316](https://github.com/tinygo-org/tinygo/issues/6316)（`CGO_CPPFLAGS=-I/usr/include` 能弄挂 `blinky1`）。

**解法（任选）：**

1. 烧录前清变量（或用本目录 `./flash.sh`）  
2. 从 `~/.zshrc` 里去掉全局 `export CGO_CPPFLAGS=...opencv`，只在做 OpenCV 的终端里临时 export  
3. 等 TinyGo 修 #6316（stdlib 不再吃用户 CGO_*）

## 构建 / 烧录

```bash
cd /home/kekys/github/tinygo

# 推荐：包装脚本（自动 unset 污染变量）
./examples/oleddma/flash.sh

# 或手动：
env -u CGO_CPPFLAGS -u CGO_CFLAGS -u CGO_LDFLAGS -u CGO_CXXFLAGS -u PKG_CONFIG_PATH \
  -u CPATH -u C_INCLUDE_PATH \
  tinygo build -target=bluepill -o /tmp/oleddma.elf ./examples/oleddma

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
