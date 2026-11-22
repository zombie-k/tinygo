---
name: stm32-tinygo-car
description: Use when working on this repository's STM32F103C8T6 TinyGo car firmware — building, flashing, debugging PS2/servo/motor/ultrasonic/MPU/OLED, changing the UART protocol, or tuning control parameters.
---

# STM32 TinyGo 双车技能

## 何时使用

- 修改 `app/stm32/akeman` 或 `app/stm32/arcade`
- 修改 `pkg/car`、`pkg/protocol` 或 `pkg/dwt`
- 排查 PS2、PCA9685、L298N、HC-SR04、MPU6050、OLED、UART/蓝牙问题
- 调整 PID、避障、转向、速度参数
- 更新上位机 `host/link`、`host/ioctrl`、`host/gui`

## 关键事实

- 模块 `github.com/zombie-k/tinygo`；两车独立编译、独立烧录。
- akeman：`pkg/dwt.NewTicker(10_000)` 10ms 节拍 + DWT 失效保护；arcade：`time.NewTicker(10ms)`。
- 最终尺寸：akeman 37,356B Flash / 7,032B RAM；arcade 59,112B / 8,764B。上限：akeman 63,000B、arcade 62,000B、RAM 12,288B。
- 协议 v1（UART1 115200 8N1）；ping 金帧 `AA 55 01 01 00 01 01 00 35 ED`；`SetPulse` 单位为微秒。
- Link 超时 500ms；GUI 仅在速度 0→非 0 或 PS2 接管后再次调速时发一次 `SetMode(3)`，之后每 200ms 只发 `SetWheel` 保活；收到 `ResultNotReady` 后停止保活，避免覆盖 PS2 优先权。
- `host/pi4b`、`host/gamepad` 使用旧 `pkg/ioctrl`，与当前固件不兼容。

## 工作流

1. 读 `CLAUDE.md` 与 `docs/implementation.md` 的相关章节。
2. 纯逻辑先在 `pkg/car` 写测试；协议先改 `pkg/protocol` 的测试（含金帧）。
3. 改完跑：

   ```bash
   go test ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link
   tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
   tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
   ```

4. 记录 Flash/RAM；akeman ≤63KB、arcade ≤62KB（arcade 余量仅约 3KB）。
5. 涉及上位机时：
   ```bash
   go build -o ./ioctrl ./host/ioctrl
   python3 -m py_compile host/gui/protocol.py host/gui/ui.py host/gui/pid.py host/gui/simulator.py
   ```
   也可用 `PYTHONPYCACHEPREFIX=/tmp/pycache python3 -m py_compile ...` 避免在工作区生成 `__pycache__`。
6. 需要实车时，按 `docs/verification.md` 清单逐项验证；没有结果不要声称通过。

## 烧录

```bash
tinygo flash -target=bluepill ./app/stm32/akeman
tinygo flash -target=bluepill ./app/stm32/arcade
```

也可用 ST-Link + SWD（PA13/PA14）；`DisableJTAG()` 只关闭 JTAG，保留 SWD。

## 安全

- 上电默认 `ready=false`，电机不会转；按 START 或 `SetReady(1)` 才使能。
- 架起车轮再测试新的油门/转向参数。
- 舵机脉宽不要超出硬件范围：前轮 1.166–1.833ms，超声波云台 0.5–2.5ms。
- 修改协议后，先用 `./ioctrl -p <port> ping` 验证链路。
- 参数未经实车验证，写“待验证”，不要写“已调好”。

## 参考

- `references/pinout.md`：两车引脚、外设与供电
- `references/protocol.md`：帧格式、金帧、命令与遥测速查
- `references/troubleshooting.md`：常见现象与排查
- `references/control-tuning.md`：速度、PID、避障与舵机调参
- 完整文档：`docs/requirements.md`、`docs/implementation.md`、`docs/protocol.md`、`docs/hardware.md`、`docs/verification.md`
