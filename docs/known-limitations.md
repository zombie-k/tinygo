# 已知限制与待实车验证项

> 本文件是“不能声称已完成”的总表。代码通过编译/单测不等于实车通过。
> 任何实车结果只能回填到 [`verification.md`](verification.md)，不得在本表
> 里凭代码审查写“通过”。

## 1. 状态声明

- 固件：两车全功能生产入口（`akeman` / `arcade`，视觉跟随复用 `MODE_OFFBOARD + CAP_GIMBAL`）已完成 `apprun.App.Run` 统一收敛、编译期 `control.Caps` DCE 裁剪、统一 4KB 栈 `targets/bluepill-4k.json`、`board.EnableWatchdog(2500)` IWDG 接入、`i2cbus.EnterControl` 硬件空闲等待与 `SWRST`+9-clock 自愈、3 样本超声中值滤波、统一 Offboard 防撞门控与 `FAILSAFE_STALL` 重武装复位修复；最新 Flash/RAM 体积已回填 `verification.md`。
- 测试：`./scripts/test.sh`（含 `gofmt`、Go 单测与 `-race`、`scripts/gen-protocol.py --check`、Python 38 项单测）与 `./scripts/build.sh` 均已通过。
- 实车：**0 项**通过。所有方向、PID、舵机 trim、`YawSign`、`LineOrder`、阈值、`MaxPulses`、TB6612 20kHz/STBY、IWDG 2.5s 喂狗余量、OLED DMA 与长稳均未验证。

## 2. 未标定的参数（必须实车测量）

| 参数 | 默认 | 风险 | 标定方法 |
|------|------|------|----------|
| `Speed.MaxPulsesL/R` | 370 | 闭环目标速度偏差大、堵转误判 | 开环满速直行，读 50ms 增量；左右分开填 |
| `Speed.EncoderSignL/R` | 1 | 正反馈、飞车或堵转锁存 | 手推前进看计数符号；反向填 -1 |
| `Speed.Kp/Ki/Kd` | 500/800/0 | 振荡、过冲、稳态误差 | 见 `docs/speed-pid-tuning.md`；可用 `host/desktop/autotune.py` 自动辨识+调参，或 `examples/speed_pid_tune` 扫描 |
| `Speed.MinPWM/SlewLimit` | 5/30 | 低速不转或换向冲击 | 从小目标起步；按电池/机械调整 |
| `Speed.StallPWM/Cycles` | 60/20 | 正常起步误锁或真堵转不锁 | 架起/堵住车轮分别验证 |
| `Servo.TrimNs` | 50,000 | 直线跑偏 | disarm 下 `servo 0 90`，10–20µs 步长 |
| `YawSign` | 1 | Auto 转向过大/反向 | 手动右转看 yaw 增减 |
| `LineOrder` | Tracking1Leftmost | 循迹反向修正 | 线放 Tracking1 下看 `E:`/`Trk:` 符号 |
| 避障阈值/超时 | 350mm/250ms 等 | 误触发或反应慢 | 卷尺/秒表逐项验证 |

## 3. 新能力专项风险

| 项 | 风险 | 当前缓解 | 关闭/降级条件 |
|----|------|----------|----------------|
| TB6612 / TIM4 节拍冲突 | TinyGo 默认 TIM4 做 Sleep 节拍，电机 PWM 也占 TIM4 → Sleep 偏短/像卡死；曾误判为 20kHz 问题 | `scripts/patch-tinygo-f103-tick.sh` 把节拍改到 TIM1；默认恢复 20kHz | 升级 TinyGo 后须重打补丁；用秒表核对 `Sleep(5s)` |
| STBY 配置 | `HasSTBY=false` 但模块 STBY 未上拉 → 电机不转 | PCB 默认硬件上拉；文档标注 | 实测不转先查 STBY；接 GPIO 时置 true/PB0 |
| 编码器闭环 | `MaxPulses`/PID 未标定 → 振荡或堵转锁存 | 默认开启；可 `closedloop 0`；堵转撤销武装 | 未标定前不得载人/高速；先架起车轮；建议用 `autotune.py` |
| 编码器方向 | `EncoderSign` 错 → 正反馈 | 可运行时 `speedpid`/重编译修正 | 首次闭环前必须手推确认 |
| 堵转锁存 | 误判导致中途停车 | `FailsafeStall` 锁存并立即 `Speed.Reset()` 释放内部锁（`control.Arm` 重武装不再二次误触发） | 排查机械/编码器后再 arm；可调大 `StallCycles` |
| IWDG 硬件看门狗 | 启动校准后启用 2500ms 超时（按最坏 60kHz LSI 仍 ≥1660ms 余量）；若单拍阻塞超时会触发芯片复位 | 仅在 2s MPU 校准后开启，每 10ms 喂狗，PS2 `Reconfigure` 前亦主动喂狗，OLED DMA 有 100ms abort 上限 | 先刷 `examples/watchdog_dma` 验证喂狗与超时复位行为 |
| OLED 整帧 DMA | 与 PCA9685/MPU 抢 I2C；DMA 异常卡住 | 上电与运行期均支持 `RecoverI2C` 9 时钟 + `I2C1.SWRST`；控制事务经 `i2cbus.EnterControl` 抢占并等待物理 STOP/BUSY 空闲；DMA 有 100ms 超时 abort | 实车 I2C 异常时排查上拉/线长或降速至 100kHz |
| 重烧后 OLED Init 失败 | 上一帧中途复位，OLED 拉住 SDA | 两车/示例在 I2C Configure 前 `RecoverI2C`；示例重试一次 | 仍失败查 0x3C/PB6/PB7/上拉/共地 |
| DMA 帧率 | 400kHz 下约 23ms/帧，20Hz 理论值受丢帧限制 | 250ms 重绘 + 50ms 最小间隔；忙则丢帧 | 显示不是控制路径；必要时降低重绘频率 |
| 堆内存 | `-size short` 不统计 OLED `Device` | `TestDeviceSizeBudget` ≤2100B；实际估算约 6.4KB | 新增堆对象前重新估算 RAM |
| 闭环遥测语义 | `encL/encR` 是 50ms counts/s，不是累计 | 文档/协议已注明 | 上位机不得把它当累计里程 |
| 行人跟随几何 | 摄像头高、躯干高、40% 距离差等需按实车复核（`VFOVDeg` 默认 33.1°） | 差得过大时油门归零；近距半身裁切（底边 ≥96%）跳过否决 | 先用 `vision/sim/{sim3d.py,sim3d.html}` 与 `vision/follow/cmd/preview` 验证，再按 `docs/person-follow.md` 实测 `DefaultParams` |
| 跟随未上地 | 帧率、轮向、俯仰方向、声呐打地都还没在车上看过 | 油门封顶 25；超声小于 350mm 停车；水平云台锁中；相机断流 300ms 停车 | 架空看完方向再上地；不要为了跟得上把油门调过 25 |

## 4. 原有未验证项（仍然有效）

- 实车电源/电池内阻、双电机+双舵机堵转、连续 10 分钟稳定性。
- I2C 400kHz 在长线/强干扰下的可靠性；必要时降 100kHz。
- PS2 电气时序、接收器兼容性、失联 150ms 停车与恢复后不自动 arm。
- 超声 4m/无效回波、3 样本中值滤波延迟、扫描舵机机械到位与角度标定。
- 转向舵机机械端点/trim、声呐舵机 0/90/180 与车头方向。
- 避障 FSM 实际转向角度、扫描时间（约 1.1–1.2s）、总时长硬上限（10s）与地面摩擦。
- IWDG 硬件看门狗：代码已接入两车入口（2500ms），但尚未在 Blue Pill 实板验证 LSI 频偏与异常复现。
- 参数不持久化：所有主机调参重启回默认值。

## 5. 上位机、蓝牙、调试与示例

- `host/desktop`（唯一原生 Qt 地面站，含 `autotune.py` 自动调参）只通过离线仿真与单元测试；尚未在真实 STM32 + HC-05 链路上做长时间驾驶/调参验证。旧版 `host/gui` 已归档至 `legacy/host/`。
- `host/bluetooth/btctl.py` 的 AT 扫描/配置/rfcomm/Ping 尚未在真实 HC-05 上逐项验证；`configure` 会持久化模块参数，必须先 dry-run 再 `--apply`。
- `vision/follow/cmd/preview`、`vision/follow/cmd/simstep` 与 `vision/sim/{sim3d.py,sim3d.html}` 用于桌面算法验证与参数预演，不能替代树莓派真实帧率、光照与机械实车测试。
- `firmware/examples`（含 `watchdog_dma`/`oled`/`oled_demo`/`bluetooth`/`servo_ps2` 等）不是生产固件：不包含安全状态机、Link/权限、模式仲裁；不能替代 HW-01..HW-17 或 A1–A10。

## 6. 不得声称的内容

在 `verification.md` 的实车项（含 A6–A10）回填前，不得写：

- “闭环速度已调好/速度稳定”；
- “TB6612 20kHz / TIM1 节拍补丁 / IWDG 看门狗已实车验证”；
- “OLED DMA 无冲突/不卡顿”；
- “实车验证通过”或“全部验收通过”。

只能写“编译/单测/仿真通过”和“待实车验证”。

## 7. 相关文档

- 实车清单与结果：[`verification.md`](verification.md)
- 硬件接线与故障：[`hardware.md`](hardware.md)
- 算法原理与推导：[`algorithms-and-theory.md`](algorithms-and-theory.md)
- 速度环与自动调参：[`speed-pid-tuning.md`](speed-pid-tuning.md)
- 视觉跟随部署、PC 调试与 3D 仿真：[`person-follow.md`](person-follow.md)（架构与控制律见 [`vision-design.md`](vision-design.md)）
- 协议命令：[`protocol.md`](protocol.md) §3.2
