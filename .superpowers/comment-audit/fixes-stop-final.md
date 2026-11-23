# Stop/动作边界最终修复报告

## 状态

- 状态：完成。
- 范围：`firmware/internal/control`、`firmware/internal/comm`、
  `firmware/akeman/main.go`、`firmware/arcade/main.go`。
- 对应审查问题：audit-fix review 的 Stop/action 边界残留（3 项）。

## 修复内容

### 1. 上位机 Stop 在该 tick 为最终语义（非 Link）

- `control.Inputs` 新增 `SuppressStart bool`（`control/types.go`），注释说明
  应用层在本拍批次含被接受的 Host Stop 时置位，START 不得在同 tick 重新武装。
- `control.handleButtons`（`control/mode.go`）在非 Link 的 `BtnStart`
  武装/切换块增加 `&& !in.SuppressStart` 条件；SELECT 仍最先处理，模式键/
  速度档不受影响（模式键会 disarm，速度档在未武装时无害），Link 照旧忽略
  START。`handleButtons` 文档同步说明。
- 新增 `TestSuppressStartKeepsDisarmed`（`control/mode_test.go`）：状态为
  `FailsafeDisarmed`、`Armed=false`，PS2 `Pressed=BtnStart`、
  `SuppressStart=true`；`Update` 后必须仍 `Armed=false` 且保留
  `FailsafeDisarmed` 锁存。
- 两车 `main.go` 在 `frame := control.Update(...)` 之前设置
  `in.SuppressStart = batch.Stop`，并加中文注释。

### 2. comm Stop-wins 动作契约

- `comm.HandleBatch`（`comm/commander.go`）在处理完所有帧后，若 `b.Stop`
  为真再调用一次 `b.clearActions()`，因此 Stop 之后到达帧追加的动作也被丢弃。
- `Batch.Stop`、`clearActions`、包级安全说明与 `system()` Stop 分支注释统一
  改为 stop-wins 措辞：Stop 赢过整批（动作），应用层据此清主机覆盖并抑制
  同拍 START。
- 测试：`TestActionAfterStopSurvives` 重命名为
  `TestActionAfterStopDiscarded`，断言 `[Stop, SteeringAngle]` 中
  `ActionN == 0`；同一测试追加一个不含 Stop 的批次作对照，验证正常批次仍
  产生 `ActionSteeringAngle`。`TestStopClearsEarlierActions` 注释补充两个
  方向共同覆盖 stop-wins。

### 3. 任何武装/模式变化都跳过动作批

- 两车 `main.go` 的动作执行条件由
  `!stopped && !(prevArmed && !st.Armed) && st.Mode == prevMode` 改为
  `!stopped && st.Armed == prevArmed && st.Mode == prevMode`。
- 这样 unarmed→armed 的 tick 同样跳过整批动作：未武装时被接受的调参动作
  不能在同一拍 START 武装后执行而留下潜在主机覆盖。注释同步改为“武装状态
  或模式发生变化（任一方向）”。

## 验证

```text
gofmt -l firmware/internal/control firmware/internal/comm firmware/akeman firmware/arcade
（无输出）

go test -count=1 ./firmware/internal/control ./firmware/internal/comm
ok   github.com/zombie-k/tinygo/firmware/internal/control
ok   github.com/zombie-k/tinygo/firmware/internal/comm
```

`tinygo build -target=bluepill -size short`：

| 固件 | code | data | bss | flash | ram |
|------|------|------|-----|-------|-----|
| AkeMan | 32980 | 1796 | 2520 | 34776（约 34.0KB） | 4316 |
| Arcade | 29444 | 1796 | 2520 | 31240（约 30.5KB） | 4316 |

改动前同一命令的基线：AkeMan 35560、Arcade 32232 字节（即预期中的
35.6KB / 32.3KB，十进制）。本次两车均减少约 0.8–1.0KB：`control.Update` 与
`comm.HandleBatch` 都已内联进 `main.main`，符号对比显示只有 `main.main`
及若干 `OUTLINED_FUNCTION_*` 大小变化，没有功能代码被删除（`ApplyAction`
等仍被内联调用），属于 LLVM 内联/调度随新条件变化的结果。内存占用不变，
flash 余量更大。

## 待同步文档（本次未改）

1. `docs/implementation.md` §7.2（约 566–577 行）：
   - “Stop/模式/arm 转换还会清掉本批更早的驱动**和动作**（`clearActions`）”
     需改为：Stop 赢过整批——`HandleBatch` 返回前清空 `Actions/ActionN`，
     包括 Stop 之后帧追加的动作（驱动仍只清 Stop 之前的部分）。
   - “主环在 `control.Update` 前保存 `prevArmed/prevMode`；若本拍变为
     disarmed 或模式变化……整批 `Actions` 跳过”需改为：武装状态任一方向
     变化（含未武装→武装）或模式变化都跳过整批动作；并提及
     `in.SuppressStart = batch.Stop`。
2. `docs/implementation.md` §7.3（约 604–607 行）：
   - “comm 在 `Stop`/`SetReady`/模式转换时清空本批早先的 Action；主环在本
     拍 disarm/切模式时跳过整批 Action”需区分：Stop 清整批 Action，
     SetReady/模式转换只清此前 Action；主环在武装状态任一方向变化或模式
     变化时跳过。保证范围从 `[SteeringAngle, Stop]` 扩大到
     `[Stop, SteeringAngle]`。
3. `docs/implementation.md` §6.5（约 518–521 行）主机 Stop / PS2 SELECT
   条目：补充“同一 tick 的 PS2 START 不会在 Host Stop 之后重新武装”。
4. `docs/protocol.md` §6.2（约 289–291 行）Stop 条目：补充 stop-wins 契约：
   同一处理批次内的动作（包括 Stop 之后帧产生的）全部丢弃；应用层同 tick
   抑制 START。§6.2 的 `Link 会话` 示例无需改动。

## 提交

`fix(control): make stop final for the tick and drop stopped actions`
