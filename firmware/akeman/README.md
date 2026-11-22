# AkeMan 固件（重写版）

PCB V2 + STM32F103C8T6。设计见仓库 `docs/stm32-project/10-akeman-rewrite-design.md`。

## 源文件

| 文件 | 职责 |
|------|------|
| `main.go` | 启动与调度环 |
| `runtime.go` | 运行时状态 |
| `hw.go` | 外设初始化（RecoverI2C / oleddma / MPU…） |
| `chassis.go` | 差速底盘 + 舵机（`i2cbus.RunControl`） |
| `input.go` | PS2：模式 / ready / level / SELECT |
| `mode_manual.go` | 手动 |
| `mode_tracker.go` | 循迹 |
| `mode_auto.go` | 自动避障 FSM |
| `ui.go` | OLED 调试（FlushAsync） |
| `uart_cmd.go` | UART 舵机命令入队 |
| `_bak/` | 旧实现备份（不参与编译） |

## 构建

```bash
tinygo build -target=bluepill -o /tmp/akeman.elf ./app/stm32/akeman
tinygo flash -target=bluepill ./app/stm32/akeman
```
