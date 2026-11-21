# examples/mpu — MPU6050 标准驱动板级测试

驱动：`sensor/mpu6050`（零偏校准 + 偏航积分 + i2cbus）。

## 接线

| 设备 | 引脚 |
|------|------|
| MPU6050 | I2C1 PB6/PB7，地址 0x68，3.3V |
| OLED | 同总线 0x3C |
| UART1 | 115200 |

开机 `AutoSetYawAxis()`：按静止重力选 X/Y/Z。期望：水平转向 yaw 变，抬头俯仰 yaw 基本不变。

## 烧录

```bash
./examples/mpu/flash.sh
```

## 预期

1. `configure` 失败 → 屏显 `MPU FAIL`，LED 快闪  
2. 成功 → `calibrating`（保持静止）  
3. 轮询：`Yaw xx deg` + 加速度/陀螺；手动转车约 90°，yaw 应接近 ±90  
4. UART 周期打印 yaw / a / g  
