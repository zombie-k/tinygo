# legacy — 实验与历史代码归档

## 归档目的

本目录收纳 2026-11 分层重写之前的实验目录、未被生产入口导入的旧包、历史备份与旧文档。
保留它们是为了查阅历史实现与调试经验，**不是** 当前固件的一部分，也不作为权威实现。

## 目录地图

| 路径 | 来源 / 说明 |
|------|-------------|
| `test/` | 原根目录 `test/`：各外设最小验证程序 |
| `terminal/` | 原 `terminal/`：LED / 电机 / 舵机终端演示 |
| `xiangqian5/` | 原 `xiangqian5/`：历史小车固件 |
| `stm32/` | 原根目录 `stm32/`：历史 STM32 实验入口 |
| `examples/` | 原 `examples/`：OLED DMA、MPU6050 DMP 示例 |
| `host/test/`、`host/uart/` | 原 `host/` 下的旧上位机工具 |
| `pkg/playstation/`、`pkg/dma/`、`pkg/uart/`、`pkg/oled-display/` | 生产入口已不再导入的旧包 |
| `pkg/board/`、`pkg/device/`、`pkg/display/`、`pkg/dwt/`、`pkg/encoder/`、`pkg/i2cbus/`、`pkg/ioctrl/`、`pkg/oleddma/`、`pkg/pid/`、`pkg/remote/`、`pkg/servoctrl/`、`pkg/tool/` | 分层重写完成后（Task 21）整体迁入的旧 `pkg/` 包；生产已改用 `firmware/internal/*` |
| `sensor/display/`、`sensor/ir/`、`sensor/ir_remote/`、`sensor/sound/`、`sensor/mpu6050dmp/` | 生产入口已不再导入的旧传感器包 |
| `sensor/motor/`、`sensor/tracking/`、`sensor/ultrasonic/`、`sensor/mpu6050/` | 分层重写完成后（Task 21）整体迁入的旧 `sensor/` 包 |
| `akeman-bak/` | AkeMan 重写前的 `car.go` / `avoid.go` 备份 |
| `firmware/internal/drivers/motor/l298n.go` | 原 `firmware/internal/drivers/motor/l298n.go`：L298N 100Hz 实现，已被 TB6612FNG 驱动取代（2026-11-23） |
| `archive/app-stm32-README.md` | 原 `app/stm32/README.md` 历史说明（路径已过时） |

## 使用约定

- `legacy/` **不参与正式构建**；两车正式入口在 `firmware/akeman` 与 `firmware/arcade`。
- **不保证 `go build ./legacy/...` 可以通过**：部分代码依赖已删除的包或 TinyGo 专属 API，仅作历史参考。
- 归档时已把指向被移动包的旧 import 批量改为 `github.com/zombie-k/tinygo/legacy/...`。
  迁移完成后根目录已无旧 `pkg/`、`sensor/`；唯一仍指向生产路径的是
  `legacy/pkg/tool` 对 `pkg/textfmt` 的纯包依赖（`pkg/` 现只剩 `protocol`、`textfmt`）。
- 新增实验请放 `firmware/` 之外的新目录并在验证后决定是否归档，不要把 `legacy/` 当作主架构。

相关归档：`docs/archive/stm32-project/`（原 `docs/stm32-project/`）、`host/bluetooth/`（原 `utils/bluetooth/`）。
