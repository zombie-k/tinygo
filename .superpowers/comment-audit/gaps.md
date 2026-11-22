# 中文注释终审缺口（只改注释）

## 必须修正（注释与实现不符）

1. `firmware/akeman/config.go:39`：45° 滞回注释写成“45° 落后不超过 100mm 时仍优先 90°”，实际 `avoidChoose` 是“优先 45°”。改为：45° 落后不超过 100mm 时优先 45°，否则保持 90°。
2. `firmware/internal/control/line.go:4,15`、`firmware/internal/control/types.go:180`：注释说低有效取反由 tracking 驱动完成，实际 `tracking.Read()` 返回原始电平，取反在应用层 `ReadInputs`（`firmware/akeman/hardware.go`、`firmware/arcade/hardware.go`）。改为“由应用层采样时取反”。
3. `firmware/internal/comm/commander.go:61-62`、`firmware/internal/control/types.go:171`：`LastDriveMs` 被描述为“最后一条被接受的驾驶命令”，但 comm 在权限/armed 检查前就刷新它，格式正确的被拒绝 Drive/Wheel 也会保活 Link。改为“最近一次格式正确的驾驶帧时间（包括被权限拒绝的帧）”。
4. `firmware/internal/drivers/mpu6050/mpu6050.go:233-234,239-240`：±2147° 溢出说法错误。int64 累加器先除后转 int32，`yawDegrees` 约 ±2.147e9°、`GetYawCentiDeg` 约 ±2.147e7° 才溢出。改为“远超正常范围，仍建议定期 ResetYaw”。
5. `firmware/akeman/hardware.go:491-492`：“线上脉宽已是 ns”错误，线上是 µs，comm ×1000 后 `Action.A` 才是 ns。改为“Action 内已是 ns（线上 µs 由 comm ×1000）”。
6. `firmware/internal/board/board.go:39`：注释引用不存在的 `pkg/remote`；实际是 `firmware/internal/drivers/ps2`。修正。
7. 安全锁存语义：
   - `firmware/internal/control/types.go:73,133`、`firmware/internal/control/safety.go:5,83-85`：`FailsafeDisarmed` 不是“或未武装”（上电未武装是 Failsafe=false/Reason=None，只有 Stop 锁存 Disarmed）；`StopOnLinkLoss` 只作用于 PS2 丢失，Link 超时总是 disarm；“只能由操作员显式重新武装”不完整，进入 Link 也会清 Failsafe；PS2 SELECT 会 `SetMode(Manual)` 退出 Link，而 comm Stop 保持 Link。请按实际区分：Stop 原语 vs SELECT 调用者、各路径清除的锁存。
8. 缺文件头（3–8 行中文 header）：
   - `firmware/akeman/config.go`、`firmware/akeman/hardware.go`
   - `firmware/arcade/config.go`、`firmware/arcade/hardware.go`
   - `pkg/protocol/commands.go`、`pkg/protocol/mailbox.go`、`pkg/protocol/telemetry.go`（把已有文件注释移到 package 上方）
9. `host/gui/test_protocol.py`：模块 docstring 和意图注释仍是英文；加中文 header/docstring，翻译注释，测试代码不动。

## 准确性修正（建议一并）

- `firmware/internal/drivers/ultrasonic/hcsr04.go:83-90`：`Take` 先 swap 再 load，不能保证严格“一次”；改为“尽力消费一次；若新回波在 swap/load 之间到达，可能重复/丢失”。
- `firmware/internal/control/avoid.go:265-288`：yaw 判据未处理 ±180° 回绕；注释加“跨 ±180° 时依赖时间兜底”，或说明最短角差未归一化。
- `firmware/akeman/hardware.go:27,397`、`firmware/arcade/hardware.go:26,288`：“ApplyDrive 是唯一执行器写入点”不准确，`ApplyAction` 也写舵机、初始化也写；改为“唯一电机驱动写入点”或“主要执行器写入点”。
- `firmware/arcade/hardware.go:265-266`：首个 100ms 编码器窗口含义描述不准确；首个 delta 在构造后 tick 0 很小，首个完整窗口在 tick 10 结束。按实际描述。
- `firmware/internal/drivers/dwt/dwt.go:7-8,121,148-149`：“Enable 失败立即返回”不准确；`DelayNs/DelayUs` 会触发最多 10 次自检重试。修正。
- `firmware/internal/drivers/encoder/hardware.go:43`：`GetTotal` int32 长会话可能回绕，删除“不会回绕”的过度声明。
- `firmware/internal/comm/commander.go:2`：说“只通过 control API 修改 State”不准确；有直接字段赋值。改为“通过 control 的类型/API（含直接字段赋值）”。
- `firmware/internal/drivers/oled/fb/fb.go:57-60`：超宽文本部分字符可能被部分裁剪，不是整体跳过；措辞修正。
- `host/pi4b/main.go:103-107`：“非遥测帧直接忽略”近似；过滤检查了 TypeEvt+Cmd，未检查 DevSystem；补一句。
- 文件头长度整理：`firmware/internal/drivers/oled/fb/font.go`（2 行→3–8 行）、`firmware/internal/board/board.go`（9→3–8 或说明可接受）、`firmware/internal/comm/commander.go`（9→3–8）、`host/gamepad/joycon.go`（12→3–8）。

## 校验

- 只改注释；`gofmt -l firmware pkg host` 空；`go build ./host/ioctl ./host/pi4b ./host/gamepad`；Python 18 tests；`tinygo build` 两车尺寸不变（AkeMan 34,168/4,316；Arcade 62,936/6,060）。
- 提交一个 commit：`docs: 修正中文注释与实现不一致处` + `Co-Authored-By: Claude Opus 4.8 <noreply@anthropic.com>`。
- 报告追加到 `.superpowers/comment-audit/fix.md`。
