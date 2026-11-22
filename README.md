# TinyGo STM32F103C8T6 双车项目

两台基于 STM32F103C8T6（Blue Pill）的 TinyGo 小车：

| 目录 | 车型 | 说明 |
|---|---|---|
| `app/stm32/akeman` | 阿克曼 | 前轮转向舵机 + 后轮差速，MPU6050，自动避障 |
| `app/stm32/arcade` | 差速 | 左右轮差速，PS2 手动 + 循迹 |

## 构建

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
```

## 烧录

```bash
tinygo flash -target=bluepill ./app/stm32/akeman
tinygo flash -target=bluepill ./app/stm32/arcade
```

## 测试

```bash
go test ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link
```

## 文档

- 需求：`docs/requirements.md`
- 实现说明：`docs/implementation.md`
- 协议：`docs/protocol.md`
- 硬件与接线：`docs/hardware.md`
- 验证清单：`docs/verification.md`
- 重构分析：`docs/analysis.md`
