# sensor/mpu6050 — 标准车用封装

底层：`tinygo.org/x/drivers/mpu6050`  
本包：校准、偏航积分、死区、`i2cbus` 仲裁。

## API

| 方法 | 作用 |
|------|------|
| `New(bus)` | 构造（不访问总线） |
| `Configure()` | 唤醒 + WHO_AM_I |
| `AutoSetYawAxis()` | 静止重力自动选偏航轴 X/Y/Z |
| `SetYawAxis(X\|Y\|Z, ±1)` | 手动指定轴与符号 |
| `Calibrate()` | 静止零偏 |
| `Update()` | 读数 + 积分 yaw |
| `GetYawDegrees` / `GetYawCentiDeg` | 读偏航 |
| `ResetYaw()` | 清相对角 |

板级例程：`examples/mpu`。原理说明见 Project Store 文档 `mpu6050-原理与实现方案.md`。
