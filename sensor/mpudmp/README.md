# sensor/mpudmp — MPU6050 官方 DMP（MotionApps v2）

片上加载 InvenSense DMP 固件，FIFO 输出四元数；主机只解析姿态角。

| | `sensor/mpu6050`（主机积分） | **`sensor/mpudmp`（本包）** |
|--|--|--|
| 姿态 | 单轴陀螺积分 yaw | DMP 六轴四元数 → yaw/pitch/roll |
| 固件 | 无 | 每次上电写 1929B DMP |
| Configure | 快 | ~1s |
| 量程 | 默认 ±250°/s | ±2000°/s，DLPF 42Hz，200Hz |
| 适用 | 短时避障转弯 | 要俯仰/横滚或更稳短时姿态 |

旧实验包 `sensor/mpu6050dmp` 保留不删；**新代码请用本包**。

## API

```go
dmp := mpudmp.New(machine.I2C1, 0x68)
_ = dmp.Configure()          // 加载固件 + 开 DMP
// 等若干 Update 后：
dmp.ResetYaw()               // 相对偏航清零
ok, _ := dmp.Update()        // 读 FIFO 一包
yaw := dmp.GetYawCentiDeg()  // 0.01°
p, r := dmp.GetPitchRollCentiDeg()
```

板级示例：`examples/mpu-dmp`。

## 接到 AkeMan 小车（可选）

现网仍用 `sensor/mpu6050`（简单、够避障）。若要换 DMP：

1. `car.go` 把 `mpu6050.New` 换成 `mpudmp.New`，删掉 `AutoSetYawAxis`/`Calibrate`，改为 `Configure` + 等包 + `ResetYaw`。
2. 主循环 `mpu.Update()` 改为 `dmp.Update()`；避障继续读 `GetYawCentiDeg()`（单位相同）。
3. I2C 保持 **100kHz**；Configure 期间勿刷 OLED（本包已 `i2cbus.RunControl`）。
4. 先烧 `examples/mpu-dmp` 确认 FIFO/姿态，再改正式固件。
5. **不要**同时链 `mpu6050` 与 `mpudmp` 操作同一芯片。

示意（勿直接整段粘贴进生产，先在示例验证）：

```go
dmp = mpudmp.New(machine.I2C1, 0x68)
if err := dmp.Configure(); err != nil { /* UART 报错 */ }
for i := 0; i < 50; i++ {
    dmp.Update()
    time.Sleep(10 * time.Millisecond)
}
dmp.ResetYaw()
// ticker:
if ok, _ := dmp.Update(); ok {
    yawCenti := dmp.GetYawCentiDeg()
}
```

固件来源：jrowberg/i2cdevlib `MPU6050_6Axis_MotionApps20`（MIT）。
