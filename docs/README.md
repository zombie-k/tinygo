# 文档索引（唯一真相）

> **本目录下的 canonical 文档（见下表）是当前固件与上位机的唯一权威文档。**
> 2026-11-24 已同步扁平重构落地：`firmware/driver`（单数）、`sonar`/`line`、
> 单一 DMA OLED、`ButtonState` 嵌入 PS2，以及 `servo_ps2`/`oled_demo`/
> `bluetooth` 等示例；实车验证状态以 `verification.md` 为准。
> 代码路径以 `firmware/akeman`、`firmware/arcade`、`firmware/follow`、`firmware/{board,comm,driver}`、
> `firmware/examples/*`、`pkg/protocol`、`pkg/textfmt`、`host/*`、`vision/follow` 为准。
> `docs/superpowers/` 是设计与实施过程记录，`docs/stm32-project/` 是更早历史
> 快照；两者只用于追溯，**不得作为修改代码的依据**。

## Canonical 文档

| 文档 | 状态 | 内容 |
|------|------|------|
| [`analysis.md`](analysis.md) | ✅ 当前 | 架构、包职责、P0/P1/P2 发现、资源基线、风险与验证边界（TB6612/速度环/DMA 后复核） |
| [`requirements.md`](requirements.md) | ✅ 当前 | 可作为重新设计唯一输入的需求基线：HR/FR/NFR/IF 编号、用例、状态机、配置默认值、验收标准、追溯矩阵、开放问题 |
| [`implementation.md`](implementation.md) | ✅ 当前 | 目录职责、启动顺序、10ms `Sleep` 网格、模式/避障/速度环算法、协议调用链、OLED 整帧 DMA、驱动加固、调参、故障排查、扩展方法 |
| [`protocol.md`](protocol.md) | ✅ 当前 | 帧格式、CRC-8、命令/结果码、速度环 0x05–0x07、遥测布局、golden 帧、时序、权限矩阵、上位机映射、错误重同步 |
| [`hardware.md`](hardware.md) | ✅ 当前 | 两车引脚、I2C/DMA 互斥、TB6612/编码器、PS2/超声/IR/循迹、供电、舵机校准、常见故障 |
| [`verification.md`](verification.md) | ✅ 当前（未实车验证） | 编译/测试命令、资源表（含堆估算）、单元测试摘要、实车清单 + TB6612/速度环/DMA 检查（待填）、回归模板 |
| [`known-limitations.md`](known-limitations.md) | ✅ 当前 | 未标定参数、待实车项、DMA/速度环风险与关闭条件 |
| [`../firmware/examples/README.md`](../firmware/examples/README.md) | ✅ 当前 | OLED/oled_demo/PS2/蓝牙/TB6612/`motor_calib`/超声/循迹/MPU/舵机/servo_ps2/编码器实机示例 |
| [`motor-calibration.md`](motor-calibration.md) | ✅ 当前 | TB6612/L298N 极性与死区标定；推荐 `examples/motor_calib` |
| [`person-follow.md`](person-follow.md) | ✅ 当前（未实车） | 树莓派行人跟随：差速新固件、只动俯仰的云台、OpenCV 采集 + ONNX Runtime |
| [`../host/desktop/README.md`](../host/desktop/README.md) | ✅ 当前 | canonical Tkinter 上位机与协议对应 |
| [`../host/bluetooth/Configuration.md`](../host/bluetooth/Configuration.md) | ✅ 当前 | HC-05 AT 配置、rfcomm 绑定与 Ping 链路测试 |

状态含义：✅ 已创建并与当前代码核对。`verification.md` 中的实车项仍全部
为“未执行”，在回填之前不得视为通过。

## 过程文档（设计 / 计划）

| 路径 | 性质 |
|------|------|
| [`superpowers/specs/2026-11-24-flat-firmware-redesign-design.md`](superpowers/specs/2026-11-24-flat-firmware-redesign-design.md) | 扁平共享重构设计 + **As-built**（当前落地） |
| [`superpowers/plans/2026-11-24-flat-firmware-redesign.md`](superpowers/plans/2026-11-24-flat-firmware-redesign.md) | 扁平重构实施计划 |
| `superpowers/specs/2026-11-22-stm32-cars-layered-rewrite-design.md` | 更早分层重写设计，**历史** |
| `superpowers/plans/2026-11-22-*.md` / `2026-11-20-*.md` | 更早计划，**历史** |

过程文档记录“为什么这样改”和当时的取舍；与当前代码不一致时，以 canonical 文档和代码为准。

## 历史归档

| 路径 | 性质 |
|------|------|
| [`stm32-project/`](stm32-project/) | 01–09 号早期分析/需求/实现文档，**历史，不再维护** |
| `legacy/`（仓库根） | 分层重写前的实验目录、旧 `pkg/*`/`sensor/*` 与 AkeMan 备份；不参与正式构建，不保证可编译 |

历史文档中的迁移前入口路径、22 字节 `pkg/ioctrl` 协议、旧 `pkg/oleddma` 的
寄存器/中断方案、`firmware/drivers`（复数）/`ultrasonic`/`tracking`、阻塞轮询
OLED、5 ticker 调度等均已过时。当前 OLED 使用 `driver/oled`（原 oleddma）
整帧 DMA（DMA1_Channel6/I2C1_TX；`Flush`/`FlushAsync`/`WaitIdle` +
`i2cbus.RunControl` 抢占）。阿克曼与街机入口仍是 `firmware/akeman` 与
`firmware/arcade`。行人跟随使用单独的差速入口 `firmware/follow`，不替换这两套。

## 阅读顺序

1. 新读者：`analysis.md`（现状）→ `requirements.md`（需求与验收）→ `implementation.md`（怎么实现/调参）。
2. 改协议：`protocol.md` + `pkg/protocol` + `firmware/comm`。
3. 接线/烧录：`hardware.md` + `firmware/board`。
4. 验证/回归：`verification.md` + `requirements.md` 的验收标准与追溯矩阵。
5. 未标定/风险：`known-limitations.md`。
6. 行人跟随：`person-follow.md`（整车）。视觉侧的设计、原理和模型导出：[`../vision/README.md`](../vision/README.md)。
7. 追溯设计动机：`superpowers/specs/2026-11-24-flat-firmware-redesign-design.md`
   （含 As-built）；更早分层稿见同目录 2026-11-22 文档。

## 文档维护规则

- 代码、协议、引脚、默认参数任一变化，必须同步更新对应 canonical 文档；过程文档不要求回填。
- 需求条目使用稳定 ID（`HR-*`、`FR-*`、`NFR-*`、`IF-*`、`AC-*`、`OI-*`）；新增需求追加新编号，不复用已删除编号。
- `requirements.md` 是重新设计的需求输入；实现细节、代码路径与测试名放在追溯矩阵和 `implementation.md`，不要把两者混成一份。
- 文档中的路径一律使用当前路径；只有明确标注“迁移前/历史”时才允许出现旧路径。
