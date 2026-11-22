# 故障排查速查

先确认供电与共地，再按现象定位。完整清单见 `docs/hardware.md` 第 10 节与 `docs/implementation.md` 第 11 节。

## 硬件类

| 现象 | 可能原因 | 排查 |
|---|---|---|
| I2C 卡死 / OLED 不亮 | 总线死锁、地址错、供电/上拉 | 固件启动已做 `RecoverI2C`（9 脉冲 + STOP）；`i2cdetect` 应见 0x3C/0x40（akeman 还有 0x68）；测 3.3V 与共地 |
| 启动卡在 `System Init...` | 从机拉死、PCA9685 未接、上拉不足 | 断开 PCA9685/MPU 单测 OLED；检查上拉；必要时 I2C 降到 100kHz |
| PS2 无连接 / `No PS2` | 接收器 5V 供电、DAT 无上拉、克隆手柄时序 | **必须 3.3V 供电**；检查四线顺序与 PA2 上拉；上电握手最多 6 次 ×500ms，可重试/换接收器 |
| 电机不转 / 方向反 | 方向引脚、PWM 通道、ENA/ENB 跳线 | 单轮测试 PB8/PB9；前进反向交换 AIN1/AIN2 或 BIN1/BIN2；`-1` 已不再被哨兵忽略，勿恢复旧逻辑 |
| 一侧车轮不转 | L298N 通道/跳线帽、PWM 引脚错 | 测对应 PWM 与方向脚；确认 ENA/ENB 跳线 |
| 舵机抖动 / 打到极限 | 脉宽超限、供电不足、未共地 | 前轮限制 1.166–1.833ms、云台 0.5–2.5ms；舵机用独立 5–6V；加大电容/单点接地 |
| 超声波一直 `-1` / `0xFFFF` | DWT 未使能、Echo 接错、无回波、超时 | `GetDistance()` 返回 `-1` 表示**无新数据**，不是 0mm；确认真 DWT、PB10/PB11、遮挡；>150ms 无新样本判无效 |
| 循迹反向 / 不循迹 | 传感器低有效、排线顺序、权重方向 | 看 `GetMask`（bit0–bit4）；压左线应左转；接反时交换 1↔5、2↔4 或确认安装方向 |
| 编码器计数不变 | A/B 相接错、未上拉、引脚被占用 | 交换 A/B 看符号；确认 PA6/PA7、PA1/PA0 |
| 运行一段时间复位 | 电机/舵机电流拉低电源 | 分离电机/舵机电源、加电容、检查电池与地线 |

## 固件 / 协议类

| 现象 | 可能原因 | 排查 |
|---|---|---|
| 上电车辆不动 | 默认 `ready=false` | 按 PS2 START 或 `./ioctrl ready 1`；Auto 下 PS2 START 切换为使能会复位避障，`ready 1` 只设置 `ready`、不复位避障 |
| `SetDrive` 返回 5（NotReady） | 不在 Link 模式 | 先 `./ioctrl mode 3` |
| Link 约 0.5s 后自动停 | 主机未在 500ms 内续期 | 用 GUI 保活（速度非 0 时每 200ms）或自行循环 `SetDrive/SetWheel`；Ping/Status 不续期 |
| Stop 后遥测仍 `mode=3` | 设计行为（Link + `ready=false`） | 重新 `SetMode(3)` 或切其他模式 |
| 自动避障不停 | 距离无效（>150ms 无新样本）或红外未触发 | 看 OLED `Dist` 与遥测 `ir_mask`；确认 `0<=dist<350mm` |
| 自动避障原地打转 | 偏航符号/安装方向、扫描角、阈值或时间兜底 | 看遥测 `yaw`；静止校准；修正 `MPUYawSign`；临时 `UseYaw=false` 验证时间兜底；必要时切 `TurnTank`/`TurnArc` |
| 循迹原地来回摆 | PID 过大、`MaxTurnMax` 过大、方向错 | 先确认压线转向方向，再降 Kp/Kd 与转向限幅 |
| 手柄按键偶尔无反应 | 50ms 轮询 + 边沿检测，极短点按漏检 | 多按一次或改用 UART 命令 |
| 串口无遥测 / 乱码 | 波特率、TX/RX 未交叉、旧固件 22 字节帧 | 确认 115200 并交叉 TX/RX；用 `./ioctrl monitor`；旧 `host/pi4b`/`host/gamepad` 与 v1 不兼容 |
| akeman 串口显示 `DWT FAIL` / `DWT STALL` | DWT 不可用或计数停摆 | 进入失效保护：只响应 `System.Ping/Status/Stop/SetTelemetry` 与 `Chassis.Stop`，其余命令返回 NotReady；复位重试，仍失败检查时钟配置 |
| Flash 超限 | 字符串格式化、重复代码、OLED/遥测过频 | 用 `tool.Itoa`、减少 OLED 行数、降低遥测频率；arcade 余量仅约 3KB，先测 `-size short` |

## 约定

- 实车验证结果写入 `docs/verification.md`；未执行的项目写“待验证”。
- 任何参数变更记录日期、旧值/新值、结果。
