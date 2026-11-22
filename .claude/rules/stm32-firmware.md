# STM32 双车固件规则（绑定）

## 目标与入口

- Target：`bluepill`（STM32F103C8T6，64KB Flash / 20KB RAM）；保留 SWD。
- 正式入口仅 `firmware/akeman` 与 `firmware/arcade`；两者都只装配硬件并跑
  单 10ms 主循环。
- 引脚真相：`firmware/internal/board`；Tracking5 AkeMan=PC1、Arcade=PC14，
  未核对不得修改。

## 包边界（单向依赖）

- 纯包：`firmware/internal/control`、`firmware/internal/comm`、
  `pkg/protocol`、`pkg/textfmt`。禁止导入 `machine`、`time`、驱动或两车
  入口；时间以 `nowMs int64` 注入，必须可在 host `go test`。
- 驱动：`firmware/internal/drivers/*` 只做电气读写，不导入两车入口。
- `host/*` 只依赖 `pkg/*`，不导入 `firmware/*`。
- 生产代码禁止导入 `legacy/`；`pkg/` 只允许 `protocol`/`textfmt`；旧 22
  字节协议已废弃。

## 单硬件所有者

- 初始化完成后，运行时只有 10ms 主循环访问 I2C、电机、舵机并写 UART；
  启动配置/MPU 校准/启动日志在进环前完成。
- 唯一 UART RX goroutine 只做 `Decoder.Feed` + `mailbox.Push`，不写 UART、
  不碰 I2C、不读写控制状态。
- 主环每拍最多 drain 4 帧；mailbox 8 槽 SPSC；不得把 `maxBatch` 调大。

## 安全门

- 所有执行器输出必须经 `control.ApplySafety` → `hw.ApplyDrive`；只有
  `Armed && !Failsafe` 才允许**运动**，否则电机 `Stop()`、转向中位、
  声呐 90°。模式、FSM、坦克转向不得直接写执行器。
- **显式例外**：主机在 `!Armed 或 Link` 下的舵机定位（`Steering.*`/
  `Sonar.SetServoAngle`，FR-ACT-04/08）是允许的调参动作，不产生运动；
  运动仍严格 armed-only。`[SteeringAction, Stop]` 同批时动作必须被丢弃；
  本拍 disarm/切模式时整批动作跳过。
- PS2 连续 3 次失败（约 150ms）锁存 `PS2Lost`；Link 500ms 无驱动锁存
  `LinkLost` 并退回 Manual；SELECT / `Stop` 永远急停并锁存 `Disarmed`。
- 上电默认 disarmed、非 failsafe；无手柄不算 failsafe；恢复后不得自动 arm。
- 被拒绝的主机命令不得改变 `control.State`；只有 `control.SetMode` 回退。

## 显示与 I2C

- 生产只用页级阻塞 SSD1306：每 250ms 重绘、每 20ms 最多刷 1 页、连续 5 次
  失败关闭显示。
- 禁止 DMA、`oleddma`、`i2cbus`、中断刷屏；所有事务有界（OLED 页共 133B：
  命令窗口 4B + 数据窗口 129B 两次事务、PCA 4B、MPU 14B），运行时只在主循环。
- `ui.Draw` 只写 framebuffer；每行用 64B 栈缓冲 + `textfmt.AppendItoa`，
  经 `fb.ShowLineBytes` 写入；不用 `strconv`/`fmt`/字符串拼接，热路径零堆分配。

## 协议

- 唯一实现 `pkg/protocol`：`AA 55 VER(0x01) TYPE DEV CMD SEQ LEN PAYLOAD
  CRC8 TAIL(0xED)`；CRC-8 poly `0x07` init `0` 覆盖 `VER..PAYLOAD`；最大 42B。
- Golden：`System.Ping` seq `0x2A` → `AA 55 01 01 00 01 2A 00 0C ED`。
- 常量/结果码只追加不重编号；不兼容变更必须升 `VER` 并同步 Go/Python/host。
- `Steering.SetPulse` 线上单位是 **µs**，固件换算 ns 并夹到
  `MinPulseNs..MaxPulseNs`；遥测固定 16B。

## 资源上限

- Flash ≤63,000B、RAM ≤12,288B；热路径禁止堆分配（固定数组）。
- 2026-11-22 复审实测：AkeMan 34,168B / 4,316B，Arcade 62,936B / 6,060B；
  Arcade Flash 余量仅 **64B**。新增字符串/抽象/日志前先评估，下一次功能
  变更前先改固定 `Sleep` 网格（OI-10）。
- 两车构建必须用 `-size short` 对比预算。

## 验证（每次改动）

- 改共享代码 / 协议 / `pkg/*` / `internal/*` → 构建两车；单车改动 → 至少
  构建该车。
- 改纯包 → `go test` 对应包；改 host → `go build ./host/ioctl ./host/pi4b
  ./host/gamepad` + Python 测试。
- 生产代码 `gofmt` 干净；改动后同步 canonical 文档。
- **不得在没有实车证据时声称已调参/已验证**；实车结果只写入
  `docs/verification.md`。

## 禁止事项

- 不合并两车底盘算法/`Update` 策略；差异放各自 `config.go`。
- 不静默删除 `legacy/` 或实验内容；不确定的旧文件移动/标注。
- 不提交 `.elf`/`.bin`/本机可执行文件。
