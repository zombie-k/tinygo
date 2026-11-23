# 已知限制与待实车验证清单

- 更新日期：2026-11-23（驱动层重写：TB6612 + OLED DMA）
- 适用固件：`app/stm32/akeman`、`app/stm32/arcade`
- 状态说明：
  - **已实现/已测试**：主机单元测试或编译验证通过。
  - **待实车**：代码已实现，但尚未在真实车辆上执行验证。
  - **已知限制**：当前设计不覆盖或明确不做的能力。

> 本文是交付时的“未完成事项”总表。未在本文标记为“已实车通过”的项目，一律视为未验证。

---

## 1. 构建、测试与资源状态

| 项目 | 状态 | 证据 |
|---|---|---|
| 主机单测 | 已实现/已测试 | `go test ./drivers/... ./pkg/car ./pkg/protocol ./pkg/pid ./pkg/tool ./host/link`，73 项 PASS（drivers 17 + 原 56） |
| 两车编译 | 已实现/已测试 | `tinygo build -target=bluepill -size short` |
| akeman 资源 | 已实现/已测试 | Flash 43,580 / RAM 7,000（上限 63,000 / 12,288） |
| arcade 资源 | 已实现/已测试 | Flash 37,212 / RAM 6,992（上限 62,000 / 12,288） |
| 上位机 `host/desktop` | 已实现/已测试（GUI 未启动） | `python3 -m py_compile host/desktop/*.py` 通过（legacy `host/gui/*.py` 一并检查）；`--self-test` PASS；`--list-ports` 可用；PTY 假设备 TX/RX/遥测解析通过；界面流程待手动验证 |
| 实车功能 | **待实车** | 见第 2 节 |
| 闭环参数标定 | **待实车** | 见第 3 节 |

构建命令：

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./app/stm32/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./app/stm32/arcade
```

---

## 2. 待实车验证清单

| ID | 项目 | 验证步骤 | 通过标准 | 当前状态 |
|---|---|---|---|---|
| HW-01 | 上电与启动 | 上电，观察 LED/OLED/UART | 启动日志、OLED 初始化、无复位循环 | 待实车 |
| HW-02 | PS2 连接与按键 | 连接手柄，测试 L1/L2/Square/START/SELECT/摇杆 | 模式切换、ready、停车、level 调整正确 | 待实车 |
| HW-03 | 非法模式命令 | 发送 `mode 9` | 返回 `ResultBadArg`，模式不变 | 待实车 |
| HW-04 | 手动驾驶 | 前进/后退/左转/右转，逐级 level | 方向正确，无失控，低速可转向 | 待实车 |
| HW-05 | 循迹 | 直线/左弯/右弯/丢线 | 不脱线，丢线按现状直行 | 待实车 |
| HW-06 | 超声波 | 与卷尺对比 100/300/1000mm | 误差在可接受范围，近距离盲区有记录 | 待实车 |
| HW-07 | 避障 | 左/右/双侧红外、正前方 35cm、4 方向扫描 | 停车、选向、45/90/180 转向符合预期 | 待实车 |
| HW-08 | 弧线 vs 坦克 | 切换 `TurnMode`，同一障碍对比 | 记录通过性、打滑、耗时，确定默认值 | 待实车 |
| HW-09 | MPU 偏航 | 右转 90°，记录 yaw 符号/误差；静止漂移 | 符号正确，90° 误差可接受；漂移有记录 | 待实车 |
| HW-10 | 失联与安全 | 手动/循迹/自动中拔 PS2；再发 `ready 1`；Link 超时 | 非 Link 立即停车；`ready 1` 不复驶；Link 500ms 停 | 待实车 |
| HW-11 | Link/GUI 接管 | `host/desktop` UART 驾驶中按 PS2 L1/L2；收到 `ResultNotReady` 后再次操作 | PS2 立即接管；GUI 停止续期，用户显式重新“启用 UART 驾驶”后才恢复 | 待实车 |
| HW-12 | OLED/I2C 长跑 | 连续 10 分钟，观察 OLED/MPU/舵机 | 无 I2C 死锁、无复位、遥测与 OLED 一致 | 待实车 |
| HW-13 | 闭环方向 | 架起车轮，开环 `closedloop 0`，点动前进 | 两轮同向；若反，调整 `EncoderSign` 或交换 A/B | 待实车 |
| HW-14 | 闭环标定 | 开环 100% 跑 50ms 周期，读 `SpeedL/SpeedR` | 记录左右满速脉冲数，写入 `maxpulses` | 待实车 |
| HW-15 | 闭环低速/高速 | 闭环 20%/50%/80% 各 10s | 速度稳定、无明显振荡；堵转能停机 | 待实车 |
| HW-16 | 堵转保护 | 车轮顶住障碍，给 50% 目标 | 连续无脉冲后停机并进入非 ready；重新上电恢复 | 待实车 |
| HW-17 | 归档隔离 | 根目录 `go test ./pkg/...`、`go test ./drivers/...`、按 README 构建 | 不进入 `archive/`；两车构建不受影响；活跃代码不导入旧驱动路径 | 待实车/编译已验证 |
| HW-18 | TB6612 STBY | 默认配置（STBY 硬件上拉）使能；再将 STBY 接 GPIO 并置 `HasSTBY=true`，拉低/拉高 | 默认电机可转；拉低立即停转，拉高恢复 | 待实车 |
| HW-19 | TB6612 20kHz/刹车/滑行 | 示波器测 PB8/PB9；调用 `Stop()`/`Brake()`/正反转 | 周期约 50µs；滑行/刹车/正反转符合真值表；无异常发热 | 待实车 |
| HW-20 | OLED DMA vs 阻塞 | 250ms 刷新 10 分钟；`SetDMA(false)` 对比 | DMA 刷新稳定、主循环不被 23ms 阻塞；忙时丢帧不撕裂；阻塞回退可用 | 待实车 |
| HW-21 | 驱动层接口与回归 | 检查两车以 `drivers/*` 接口持有设备；`go test ./drivers/...`；两车构建 | 73 项 PASS；尺寸 43,580/37,212；旧驱动无引用 | 编译/单测已验证；实车待复核 |

---

## 3. 编码器闭环标定步骤（待实车）

默认配置：`Enabled=true`、`MaxPulsesL/R=370`、`Kp=500, Ki=800, Kd=0`、`SlewLimit=30`、`StallPWM=60`、`StallCycles=20`、50ms 控制周期。默认值只是 JBG520 的估算，**必须标定**。

1. 架起车轮，确保车上电后 `ready=false`。
2. 连接上位机：
   ```bash
   go build -o ./ioctrl ./host/ioctrl
   ./ioctrl -p /dev/rfcomm0 closedloop 0
   ./ioctrl -p /dev/rfcomm0 mode 3
   ./ioctrl -p /dev/rfcomm0 ready 1
   ./ioctrl -p /dev/rfcomm0 wheel 100 100
   ```
3. 读取遥测 `SpeedL/SpeedR`（`monitor` 或 `status`）。若前进时速度为负，调整对应 `EncoderSign` 为 `-1`（当前需改 `config.go` 后重新编译；后续可加协议设置）。
4. 记录 100% 目标下每个 50ms 周期的稳定脉冲数，设为 `maxpulses <left> <right>`。
5. 设回闭环：
   ```bash
   ./ioctrl -p /dev/rfcomm0 speedpid 500 800 0
   ./ioctrl -p /dev/rfcomm0 closedloop 1
   ./ioctrl -p /dev/rfcomm0 ready 1
   ./ioctrl -p /dev/rfcomm0 wheel 30 30
   ```
6. 从小到大测试 20%/50%/80%，若振荡：先降 `Kp`/`Ki`，再考虑加 `Kd`；每次只改一个参数。
7. 记录最终参数到 `docs/verification.md`，并在 `config.go` 固化默认值。

**注意**：闭环默认开启；首次烧录务必架起车轮，或先通过 `closedloop 0` 开环确认方向。

---

## 4. 已知功能限制

1. **无硬件看门狗**：主循环若因 I2C/PS2 阻塞卡死，PWM 可能保持最后值。akeman/arcade 仅有 DWT 停摆检测与最小失效保护循环；没有独立 IWDG。
2. **arcade 未注册红外**：`IRMask` 恒 0，`FlagObstacle` 在 arcade 恒 0；避障仅 akeman 具备。
3. **MPU 无在线检测**：`drivers/imu.MPU6050` 已提供 `Healthy()`（`Configure()` 结果），但 app 的 `HasIMU` 仍依赖 `a.mpu != nil`，构造后始终非 nil；MPU 实际失效时只能依赖偏航不变 + 时间兜底。偏航漂移、符号需实车确认。
4. **I2C 400kHz 线长限制**：OLED/MPU/PCA9685 共用 I2C1；长线或弱上拉可能导致 NACK/死锁。可回退 100kHz 并把 OLED 刷新降到 500ms。
5. **无电池电压/电流检测**：不能报告电量或过流；堵转保护只依据编码器无脉冲。
6. **无编码器物理量换算**：闭环使用“每 50ms 脉冲数”，不换算成 mm/s；轮径/减速比变化需重新标定 `maxpulses`。
7. **低速脉冲少**：低速时每周期脉冲数少，PID 分辨率有限；可能出现轻微顿挫，属预期。
8. **旧 GUI（`host/gui`，legacy）已知小问题**：无效距离 `0xFFFF` 显示为 65535mm；速度曲线 y 轴从 0 开始，倒车速度为负时可能被裁剪；`pid.py` 的 Space 同时绑定 Stop/Reset（历史行为）。这些问题仅存在于 legacy 脚本，新功能只在 `host/desktop` 维护。
9. **遗留上位机**：`host/pi4b`、`host/gamepad` 已归档到 `archive/host/`，仍使用旧 `pkg/ioctrl` 协议，不兼容新固件；新控制请用 `host/ioctrl` 或 `host/desktop`（`host/gui` 为 legacy 参考）。
10. **归档代码不保证可编译**：`archive/` 仅作历史参考，已用独立 `archive/go.mod` 隔离。旧驱动已全部移走：`archive/sensor/motor/l298n.go`、`archive/sensor/tracking/track.go`、`archive/sensor/ultrasonic/hcsr04.go`、`archive/sensor/mpu6050/*`、`archive/pkg/remote/playstation.go`、`archive/pkg/display/oled.go`；混合包遗留文件（`sensor/motor/{motor,spec}.go`、`pkg/display/lcd.go`、`pkg/remote/{ir,keyboard}.go`、`pkg/encoder/{encoder,optical,software}.go`）此前已归档。活跃代码只导入 `drivers/*`，不再导入 `sensor/*`、`pkg/remote`、`pkg/display`。
11. **闭环默认开启**：首次烧录若未架起车轮，可能因 PID/方向未标定而突然转动；请先 `closedloop 0` 或架起车轮。
12. **参数不持久化**：`speedpid`/`maxpulses`/`closedloop` 通过协议设置，掉电恢复 `config.go` 默认值；需要固化的参数请改配置并重新编译。
13. **无实车验证**：HW-01..HW-21 均未执行（HW-17/HW-21 仅编译/单测层验证）；任何“已调好”的结论都必须以 `docs/verification.md` 的实车记录为准。
14. **上位机依赖**：`host/desktop` 需要 Python 系统包 `tkinter` 以及 pip 包 `pyserial>=3.5`、`matplotlib>=3.5`。PyPI 上的 `serial` 0.0.97 是无关库；若 `import serial` 成功但 `serial.tools` 缺失，请卸载它并安装 `pyserial`。安装命令见 `host/desktop/README.md`。
15. **GUI 手动验证待执行**：当前验证环境无显示器，`host/desktop` 只完成 `py_compile`、`--self-test`、`--list-ports` 与 PTY 假设备的 TX/RX/遥测解析；连接、驾驶、Link 保活、PS2 接管、急停、调参、舵机、日志/CSV、曲线等界面流程尚未启动验证，检查表见 `docs/verification.md` 3.3。
16. **旧 GUI legacy**：`host/gui` 的 `ui.py`/`pid.py`/`simulator.py` 仅作历史参考，已统一复用 `host/desktop/protocol.py`；不保证继续维护，新功能只加在 `host/desktop`。
17. **GUI 不烧录固件**：上位机只通过串口控制、调参和记录；烧录仍使用 `tinygo flash -target=bluepill`。
18. **TB6612 STBY 接线**：默认 `HasSTBY=false`，假定模块 STBY 已硬件上拉；若 STBY 悬空或接 GPIO 而未配置，电机不转，容易误判为驱动/代码故障。接 GPIO 时必须填 `STBY` 并置 `HasSTBY=true`。
19. **PWM 频率从 100Hz 改为 20kHz**：TB6612 默认 `MotorPeriodNs=50_000`，电流纹波、可闻噪声与电机发热特性随之改变；尚未实车对比，异常时不要直接恢复 100Hz，应先确认电机/驱动规格。
20. **OLED DMA 未实车验证**：DMA1_Channel6/I2C1_TX 刷屏只在编译层验证；DMA 忙时新帧会被丢弃（`Flush()` 返回 false），I2C1 与 MPU/PCA9685 共用，长线/干扰下可能 NACK/花屏。可 `SetDMA(false)` 回退阻塞 I2C，`Wait()` 等待收尾。
21. **驱动接口 Flash 开销已实测**：驱动层重写后 akeman 43,580 / arcade 37,212，较上版 +4,160/+3,120 Flash（TB6612、DMA、接口 itab）；后续新增抽象必须先测 `-size short`。
22. **旧驱动已归档**：`archive/sensor/motor/l298n.go`、`archive/sensor/tracking/track.go`、`archive/sensor/ultrasonic/hcsr04.go`、`archive/sensor/mpu6050/*`、`archive/pkg/remote/playstation.go`、`archive/pkg/display/oled.go` 不参与构建；活跃代码只导入 `drivers/*`，修改旧路径不会影响固件。

---

## 5. 关闭条件

- 每一项“待实车”在 `docs/verification.md` 中记录：日期、车辆、步骤、结果、现象、结论。
- 闭环参数标定完成后，将最终 `maxpulses`、`EncoderSign`、`speedpid` 写回 `config.go`，并更新本文第 3 节的状态。
- TB6612（HW-18/HW-19）与 OLED DMA（HW-20）完成后，在本表登记结果；未通过项不得删除。
- 若某项无法通过，记录为“已知缺陷”，不要从清单中删除；在 `docs/analysis.md` 增加根因与后续动作。
