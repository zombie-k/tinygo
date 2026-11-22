# 中文注释终审缺口修复报告

- 状态：完成。
- 范围：`.superpowers/comment-audit/gaps.md` 中“必须修正”全部 9 项与“准确性修正”全部 11 项。
- 原则：只改注释/docstring；代码、常量、签名、测试断言与行为未变；未修复注释所描述的底层问题。
- 提交：`docs: 修正中文注释与实现不一致处`。

## 必须修正

| # | 位置 | 修正内容 |
|---|------|----------|
| 1 | `firmware/akeman/config.go` | 45° 滞回改为“45° 落后不超过 100mm 时优先 45°，否则保持 90°”，与 `avoidChoose` 一致 |
| 2 | `control/line.go`、`control/types.go` | 循迹低有效取反改述为“应用层采样时完成”，不再归因 tracking 驱动 |
| 3 | `comm/commander.go`、`control/types.go` | `LastDriveMs` 统一为“最近一次格式正确的驾驶帧时间戳（包括被权限拒绝的帧）”，与 comm 在权限检查前刷新的实现一致 |
| 4 | `drivers/mpu6050/mpu6050.go` | 删除 ±2147° 错误说法；按先除后转 int32 的实际阈值改为 `yawDegrees` 约 ±2.147e9°、`GetYawCentiDeg` 约 ±2.147e7° |
| 5 | `firmware/akeman/hardware.go` | SteeringPulse 改为“Action 内已是 ns（线上 µs 由 comm 层 ×1000）” |
| 6 | `firmware/internal/board/board.go` | PS2 引用由不存在的 `pkg/remote` 改为 `firmware/internal/drivers/ps2` |
| 7 | `control/types.go`、`control/safety.go` | 安全锁存按实际区分：`FailsafeDisarmed` 仅由 Stop 原语锁存，上电未武装不置位；`StopOnLinkLoss` 仅作用于 PS2，Link 超时总是 disarm；START/SetReady(true) 清锁存并武装，进入 Link 清锁存但不武装，PS2 恢复只清 PS2Lost；Stop 原语保持模式（comm Stop 保持 Link），PS2 SELECT 另调 `SetMode(Manual)` 退出 Link |
| 8 | 两车 config/hardware、`pkg/protocol/{commands,mailbox,telemetry}.go` | 新增 3–8 行中文文件头；protocol 三个文件把原文件注释移到 `package` 上方（空行分隔，不冒充包文档） |
| 9 | `host/gui/test_protocol.py` | 模块 docstring、类 docstring 与全部意图注释改为中文；测试代码未动 |

## 准确性修正

- `ultrasonic/hcsr04.go`：`Take` 改为“尽力消费一次”，注明 swap/load 之间到达新回波可能重复或丢失；包级同样修正。
- `control/avoid.go`：`avoidTurnDone` 注明 delta 未做 ±180° 最短角差归一化，跨 ±18000（0.01°）时判据可能失真并依赖时间兜底。
- `akeman/hardware.go`、`arcade/hardware.go`：`ApplyDrive` 改述为“唯一电机驱动写入点”（舵机另由 ApplyAction/初始化写入）。
- `arcade/hardware.go`：首个编码器窗口按实际描述——构造时对齐 lastCount，tick 0 的 delta 只覆盖构造到首拍且很小，首个完整 100ms 窗口在 tick 10 结束。
- `dwt/dwt.go`：注明 Enable 自检最多重试 10 次，`DelayNs/DelayUs` 会先触发重试，全部失败才立即返回。
- `encoder/hardware.go`：删除“32 位会话内不会回绕”，改为“长时间会话可能溢出回绕”。
- `comm/commander.go`：包注释改为通过 control 的类型/API（含直接字段赋值）修改 State。
- `oled/fb/fb.go`：超宽文本按像素裁剪，行尾字符可能只画出左侧若干列，后续字符整体跳过。
- `host/pi4b/main.go`：注明事件过滤只查 TypeEvt + CmdEvtTelemetry，未校验 DEV 是否为 DevSystem。
- 文件头长度：`fb/font.go` 补至 3 行；`board/board.go` 合并至 8 行；`comm/commander.go` 合并至 8 行；`host/gamepad/joycon.go` 由 12 行压缩为 6 行。

## 验证

```text
gofmt -l firmware pkg host                         # 无输出
go build ./host/ioctl ./host/pi4b ./host/gamepad   # 通过
python3 -m unittest discover -s host/gui -p 'test_*.py'
  Ran 18 tests ... OK
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
  flash 34168 B / ram 4316 B
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade
  flash 62936 B / ram 6060 B
```

代码未变校验：

- 21 个改动的 `.go` 文件：用 Go scanner 对比 HEAD 与工作区的非注释 token 流（token 类型 + 字面量），全部 `SAME`。
- `host/gui/test_protocol.py`：AST 对比（剥离模块/类/函数 docstring）与 HEAD 一致，仅注释/docstring 变化。
