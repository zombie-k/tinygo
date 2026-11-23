# 终审同步：资源数字、stop-wins、GUI Link+Arm 与状态位标签

日期：2026-11-23
范围：文档/提示词 + host GUI/CLI 展示；未修改 `firmware/{akeman,arcade}`、
`firmware/internal/{control,comm,drivers}` 或协议线上格式。

## 最终尺寸（HEAD 实测）

TinyGo 0.44.0，`-target=bluepill -size short`：

| 固件 | code | data | bss | Flash | RAM | Flash 余量 |
|------|-----:|-----:|----:|------:|----:|-----------:|
| AkeMan | 33,140 | 1,796 | 2,520 | **34,936** | **4,316** | **28,064** |
| Arcade | 29,348 | 1,796 | 2,520 | **31,144** | **4,316** | **31,856** |

两车继续使用 `Sleep` 截止时间 10ms 网格（OI-10 关闭）。
最后代码变更 `fix(firmware): capture pre-comm state for action gating` 合入
后复测即为上表；`prevArmed/prevMode` 改为在 `comm.HandleBatch` **之前**
捕获，因此同拍 host `SetMode/SetReady` 与 PS2 状态变化也算状态迁移并丢弃
动作批。

## 已同步事实

- 尺寸终值 34,936/31,144（演进：35,080/31,464 → 34,776/31,240 → 终审
  34,936/31,144）；所有当前引用已同步，`docs/requirements.md` 1.4 变更行
  保留为**明确标注的历史**（已被 1.5 取代），
  `.superpowers/comment-audit/docs-sync.md` 标注为历史快照。
- **Stop 赢过整批**：一批含被接受的 host Stop 时，整批动作全部丢弃（含
  Stop 之后追加的动作，不限于更早帧）；重复 Stop/SELECT（无状态迁移）也
  跳过动作批；本拍任一方向 arm/模式变化同样丢弃整批动作；`prevArmed/
  prevMode` 在 `comm.HandleBatch` 前捕获，故同拍 host `SetMode/SetReady`
  与 PS2 状态变化也生效；`SuppressStart` 抑制同拍 PS2 START 重新武装。
  新增 FR-COMM-13 并写入 protocol/implementation。
- **Arcade `ActionSonarAngle` 持久**：override + 写缓存，可在 `!Armed 或
  Link` 期间跨拍保持；删除“不持久”表述。
- **`ApplyDrive`** 统一表述为“唯一电机驱动写入点”；构造与 `ApplyAction`
  也写舵机。
- **Status bit4 = `HasIMU` 能力**，遥测 bit4 = IMU 健康。host
  `status` 输出对 Status 使用新 `link.StatusFlagNames`，bit4 渲染
  `imu_cap`；遥测输出继续用 `FlagNames` → `imu`。线上位不变。
- **Link 心跳**只由 Drive/Wheel（含被拒绝的帧）、`SetMode(Link)`、
  `SetReady(true)` 刷新；Ping/Status/SetTelemetry/调参帧不保活，超时同样
  作用于 disarmed Link。host 文档与 GUI docstring 已说明。
- **Arcade UI 线误差标签**为 `Trk:`（原 `PIDerr:`）；`E:` 仅 AkeMan。
- **GUI Link+Arm**：`ui.py`/`pid.py` 的 Link 按钮改名 Link+Arm，一次点击
  背靠背发送 `System.SetMode(MODE_LINK)` 与 `System.SetReady(1)`；单独
  Arm 按钮保留用于 Stop 后重新武装。避免 500ms disarmed-Link 超时窗口。
- `docs/requirements.md` 升级到 1.4（尺寸、FR-COMM-13、Trk、imu_cap、
  GUI Link+Arm、测试 183 Go + 18 Python）；`docs/verification.md` 更新
  尺寸与测试摘要；实车清单仍全部为“未执行”。

## 验证

```bash
grep -RIn '34,776\|34776\|31,240\|31240\|28,224\|28224\|31,760\|31760\|PIDerr\|不持久\|唯一电机/舵机写点' \
  README.md CLAUDE.md AGENTS.md docs .claude firmware host | grep -v docs/superpowers
# 仅剩 requirements 1.4 历史行（明确标注“历史，资源数字已被 1.5 取代”）

gofmt -l host
# 无输出

go build ./host/ioctl ./host/pi4b ./host/gamepad
# exit 0

go test -count=1 ./host/internal/link
# ok

python3 -m unittest discover -s host/gui -p 'test_*.py'
# Ran 18 tests ... OK

python3 -m py_compile host/gui/ui.py host/gui/pid.py host/gui/protocol.py
# exit 0

go test -count=1 ./firmware/internal/control ./firmware/internal/comm \
  ./pkg/protocol ./pkg/textfmt ./firmware/internal/drivers/oled \
  ./firmware/internal/drivers/oled/fb ./firmware/internal/drivers/servo \
  ./firmware/internal/drivers/mpu6050 ./firmware/internal/drivers/ps2/buttons \
  ./host/internal/link
# 10 包全部 ok；Test 函数合计 183

gofmt -l firmware pkg host
# 无输出
```

硬件/实车验证仍**未执行**；本报告不构成已调好或已实车验证的声明。
