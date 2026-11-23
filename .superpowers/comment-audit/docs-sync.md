# 文档同步：审计修复与最终资源数字

> **历史快照（已过期）**：本报告记录上一轮同步，其中 35,080/31,464 等尺寸
> 已被后续终审的 34,936/31,144 取代（AkeMan 余量 28,064B、Arcade 余量
> 31,856B）。最新同步与验证见同目录 `final-sync.md`。

日期：2026-11-23
范围：仅文档/提示词；未修改代码或测试。

## 已同步事实

- 最终尺寸：AkeMan 35,080B Flash / 4,316B RAM（余量 27,920B）；
  Arcade 31,464B / 4,316B（余量 31,536B）。构建拆分：
  AkeMan code/data/bss = 33,284/1,796/2,520；
  Arcade = 29,668/1,796/2,520。
- Arcade 已改用与 AkeMan 相同的 `time.Sleep` 10ms 截止时间网格，
  `time.Ticker` 移除，OI-10 关闭。
- Link：`LinkTimeoutMs<=0` 回退默认 500ms，永不关闭超时；进入 Link 只清
  `PS2Lost`，`Disarmed`/`LinkLost`/`Protocol` 保留；`SetReady(true)` 清全部
  锁存并 arm；非法模式号（>3）锁存 `FailsafeModeChange`，`FailsafeProtocol`
  仍预留。
- Link 驱动锁存保持；`Batch.Stop`=主机 Stop、`FlagStopped`=SELECT，二者都
  清主机舵机覆盖。
- Arcade 能力：`HasSteeringServo=false` → `Steering.SetAngle/SetPulse/Center`
  返回 `UNSUPPORTED`；`HasIMU=false` → `IMU.ResetYaw` 返回 `UNSUPPORTED`。
  PID 增益 `0..10000`（×1000）否则 `BAD_PARAM`；`SetPulse` 线上 µs 夹到
  标定范围；Status bit4=`HasIMU`、bit3 恒 0。
- `Line.Active` 每 tick 刷新；Link 中 `PS2OK` 每 tick 刷新。
- Arcade 声呐写入缓存（相同跳过 I2C），主机声呐角度在 `!Armed 或 Link`
  下持久覆盖；PS2 状态拆为 `ps2Present`/`ps2OK`/失败计数，连续 3 次失败
  才拆本地 presence。OI-13/OI-19 关闭。
- 驱动加固：MPU yaw int32 饱和、ResetYaw 重置时间基线、采样不新建切片；
  DWT LAR 修正为 `0xE0001FB0`（M3 可能忽略）；编码器校验 TIM1/2/3/4 复用
  引脚并在不匹配时 panic；L298N PWM Configure/Channel 失败 panic；PS2 类型
  按 `DS2_*` 原始值映射；超声 `Take()` 关中断临界区 exactly-once。
- Host：`Conn.Poll/Request` 保留同一次串口读解出的多余帧（上限 32，丢最旧）；
  GUI `ui.py`/`pid.py` 有 Link/Arm 按钮和结果码显示；`simulator.py` 仍为
  历史/不兼容。
- 测试：`scripts/test.sh` 覆盖 `firmware/internal/drivers/oled` 设备测试与
  `host/internal/link`；Go 181 项、Python 18 项全部通过。

## 更新文件

`README.md`、`CLAUDE.md`、`AGENTS.md`、`docs/README.md`、`docs/analysis.md`、
`docs/requirements.md`（版本 1.3）、`docs/implementation.md`、`docs/protocol.md`、
`docs/hardware.md`、`docs/verification.md`、`firmware/README.md`、`host/README.md`、
`.claude/rules/stm32-firmware.md`、`.claude/commands/build-cars.md`、
`.claude/skills/stm32-tinygo-car/SKILL.md` 及其
`references/{pins,protocol,tuning,troubleshooting}.md`。
未触碰 `docs/superpowers/`、`docs/archive/`。

## 验证

```bash
grep -RIn '34,168\|62,936\|62,408\|余量仅 64B' README.md CLAUDE.md AGENTS.md docs .claude firmware host \
  | grep -v docs/superpowers
# 无输出

grep -RIn '接受并回 OK' docs/protocol.md
# 无输出

git diff --check
# exit 0
```

构建（TinyGo 0.44.0）：

```text
AkeMan: code 33284 data 1796 bss 2520 | flash 35080 ram 4316
Arcade: code 29668 data 1796 bss 2520 | flash 31464 ram 4316
```

`bash scripts/test.sh`：exit 0（gofmt、Go 测试、host 构建、Python 18 tests）。
实车项仍 **未验证**；本次仅文档同步。
