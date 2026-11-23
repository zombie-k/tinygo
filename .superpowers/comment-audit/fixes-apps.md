# 两车入口实现修复报告

## 状态

- 状态：完成。
- 范围：仅 `firmware/akeman` 与 `firmware/arcade`；未改动 `control`/`comm`/
  驱动/上位机。
- 对应审查问题：`apps.md` 第 2、3、4、6、7 条。

## 修复内容

### 1. Arcade PS2 状态分离（`firmware/arcade/hardware.go`、`config.go`）

- `ps2Present` 恢复为“接收机已完成握手”：只有连续 `ps2FailLimit`（3）个坏包
  才清除，任何好包立即恢复。
- 新增 `ps2OK`（最近一次快读有效）与 `ps2FailCount`（封顶 3，避免 uint8 回绕）。
- `ReadInputs` 的 `PS2Input.Present` 改报 `ps2OK`，安全层能按坏包计数锁存
  `PS2Lost`，但 UI 的握手位不再因单帧丢失闪烁。
- `readPS2` 失败：`ps2OK=false`、计数 +1（封顶），达到 3 次才清
  `ps2Present`；成功：两者置真、计数清零。
- `servicePS2Recovery` 仅在未武装且 `ps2Present==false` 时运行；握手成功将
  `ps2Present`/`ps2OK` 置真、计数清零。
- 新增常量 `ps2FailLimit uint8 = 3`，与 AkeMan 对齐。

### 2. Arcade 声呐持久覆盖 + 写缓存（`firmware/arcade/hardware.go`）

- 新增 `hostSonarAngle`、`hostSonarActive`、`lastSonarAngle`、`sonarAngleSet`
  以及 `lastMode`/`lastArmed`/`lastFailsafe`/`lastReason`。
- 上电 `SetAngle(90)` 改走 `setSonarAngle(90)`，写缓存同时预热。
- `ApplyDrive` 复制 AkeMan 的迁移清除逻辑：模式切换、Link 之外重新武装、
  进入 `FailsafeDisarmed` 时调用 `clearHostOverrides()`。
- `hostTune := control.HostAllows(st, control.PermTune)`；有覆盖时用
  `hostSonarAngle`，否则用 `frame.SonarAngle`；`>=0` 时经 `setSonarAngle`
  写入，相同角度不再产生 I2C 事务。
- `ApplyAction` 的 `ActionSonarAngle` 记录持久覆盖并经缓存写入；
  `ActionSteering*`/`ActionResetYaw` 保持 no-op（comm 已按 `cfg` 拒绝）。
- 结果：未武装/Link 下 `Sonar.SetServo` 跨拍保持；Manual/Tracker 约
  100 次/秒的重复角度写入被消除。

### 3. 两车 Stop/SELECT 清除覆盖（`firmware/akeman/main.go`、`firmware/arcade/main.go`）

- `frame := control.Update(...)` 之后、`hw.ApplyDrive(...)` 之前新增：

  ```go
  if batch.Stop || frame.Flags&control.FlagStopped != 0 {
      hw.clearHostOverrides()
  }
  ```

- 覆盖上位机 Stop 与 PS2 SELECT，包括车辆已处于 `FailsafeDisarmed` 的重复
  触发，无需等待状态迁移；原有“本拍 disarm/切模式则跳过动作批”逻辑保留。

### 4. Arcade UI 标签（`firmware/arcade/ui.go`）

- 第 4 行标签 `PIDerr:` 改为 `Trk:`，注释说明其显示 `Line.LastError`
  （循迹线误差，非 PID 内部误差）；布局宽度不变。
- 同步修正 PS2 位注释为“已握手（连续 3 个坏包才清除）”。

## 验证

- `gofmt -l firmware/akeman firmware/arcade` → 无输出。
- `tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman`
  → 成功，code 33284 / data 1796 / bss 2520，flash 35080 / ram 4316（约 34.3KB）。
- `tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade`
  → 成功，code 29668 / data 1796 / bss 2520，flash 31464 / ram 4316（约 30.7KB）。
- 仅构建验证（入口依赖 machine）；未运行 host 测试。

## 提交

`fix(firmware): persist Arcade sonar override and clear overrides on stop`
