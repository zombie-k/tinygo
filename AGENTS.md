# AGENTS.md — Agent 入口

仓库：`github.com/zombie-k/tinygo`。**先读根目录 `CLAUDE.md`**，它是本仓库的
系统提示词与硬性规则；本文只做索引。

## 切入点

- `firmware/akeman/` — AkeMan 完整车（Manual/Tracker/Auto/Link）
- `firmware/arcade/` — Arcade 简易车（Manual/Tracker/Link）

从入口沿真实 import 链追踪 `firmware/internal/*`、`pkg/protocol`、
`pkg/textfmt`。旧 `pkg/*`（除 protocol/textfmt）与 `sensor/*` 已整体归档到
`legacy/pkg`、`legacy/sensor`；`legacy/` 是历史/迁移期代码，生产禁止导入，
也不得当作权威实现。

## 关键现状（2026-11-23 复审）

- 最终尺寸：AkeMan 37,368B Flash（bss 4,316B）；Arcade 33,864B（bss
  4,316B），预算 63,000B / 12,288B。OLED `Device` 在堆上（约 2.1KB），
  `-size short` 不计；实际 RAM 估算约 6.4KB。两车均用 `Sleep` 固定 10ms 网格。
- 执行器：TB6612FNG，默认 20kHz，STBY 可选 GPIO；`Stop` 滑行、`Brake`
  短路刹车。L298N 实现已归档到 `legacy/firmware/internal/drivers/motor/`。
- 速度环：`control.SpeedState`，50ms 周期，前馈+增量 PID、斜率、死区、
  堵转锁存（`FailsafeStall`）；控制层输出 `DriveFrame.PWML/PWMR`，
  `hw.ApplyDrive` 只按 PWM 写 TB6612。`MaxPulses` 默认 370，未实车标定。
- OLED：水平寻址整帧 `0x40+1024B`，DMA1_Channel6/I2C1_TX 非阻塞；DMA 忙
  或失败回退阻塞；其他 I2C 事务先查 `hw.i2cBusy()`。250ms 重绘、50ms
  最小刷新间隔。
- Link：`LinkTimeoutMs` 默认 500ms，配置 ≤0 也回退 500ms；进入 Link 只清
  `PS2Lost`，`SetReady(true)` 清全部锁存并 arm；驱动锁存最后一条命令。
  Link 心跳只由 Drive/Wheel、`SetMode(Link)`、`SetReady(true)` 刷新，
  Ping/Status/调参帧不保活；超时同样作用于 disarmed Link。
- 主机 Stop 赢过整批：同批所有动作丢弃（含 Stop 之后帧追加的动作），重复
  Stop/SELECT 也跳过动作批；`prevArmed/prevMode` 在 `HandleBatch` 前捕获，
  同拍 host `SetMode/SetReady` 与 PS2 状态迁移同样丢弃动作批；
  `SuppressStart` 抑制同拍 PS2 START 重新武装。
- Arcade 能力：无转向舵机/IMU，对应 `Steering.*`/`IMU.ResetYaw` 返回
  `UNSUPPORTED`；PID 增益 `0..10000`；`SetPulse` 线上 µs 夹到标定范围。
  速度环命令 `SetSpeedPID(0x05)/SetClosedLoop(0x06)/SetMaxPulses(0x07)`
  两车都支持，权限为 PermTune。
- 测试基线：207 个 Go 测试 + 33 个 Python 测试（desktop/bluetooth/gui）；
  8 个外设示例通过 `scripts/build-examples.sh` 构建。
- Host：canonical GUI 是 `host/desktop`（连接/驾驶/调参/日志/CSV/曲线/
  `--self-test`）；`host/gui` 为 legacy；`host/bluetooth/btctl.py` 统一
  HC-05 扫描/AT 配置/rfcomm/Ping 测试。`simulator.py` 是历史旧帧。
- 外设示例：`firmware/examples/{oled,ps2,motor,sonar,tracking,mpu6050,
  servo,encoder}`，可单独 `tinygo flash`；不是生产入口。

## 文档

- 总索引与唯一真相：`docs/README.md`
- 需求/验收：`docs/requirements.md`（HR/IF/FR/NFR/AC/OI）
- 架构与现状：`docs/analysis.md`
- 实现/调参/排障：`docs/implementation.md`
- 协议：`docs/protocol.md`
- 硬件/引脚：`docs/hardware.md`
- 外设示例：`firmware/examples/README.md`
- 上位机/蓝牙：`host/desktop/README.md`、`host/bluetooth/Configuration.md`
- 验证（当前未实车验证）：`docs/verification.md`
- 已知限制/未标定项：`docs/known-limitations.md`

## Claude Code 结构

- 规则：`.claude/rules/stm32-firmware.md`
- 命令：`.claude/commands/build-cars.md`
- 技能：`.claude/skills/stm32-tinygo-car/SKILL.md`

## 输出期望

- 说明改了哪辆车、是否影响另一车。
- 给出构建/测试命令与 exit code；尺寸对照 Flash ≤63,000B、RAM ≤12,288B。
- 没有实车证据不得声称“已调好/已验证”。
