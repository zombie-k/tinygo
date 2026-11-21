# examples/mpu-dmp — 官方 DMP 水平仪

使用 `sensor/mpudmp`（MotionApps v2 固件）在 OLED 上显示俯仰/横滚/偏航。

## 烧录

```bash
chmod +x examples/mpu-dmp/flash.sh
./examples/mpu-dmp/flash.sh
```

上电后屏显 `loading FW...` 约 1 秒，然后进入水平仪。

## 与 examples/mpu 对比

| 示例 | 驱动 | 俯仰/横滚来源 |
|------|------|----------------|
| `examples/mpu` | 主机陀螺积分 | 加速度估倾角 |
| **`examples/mpu-dmp`** | 片上 DMP 四元数 | DMP 融合 |

接到小车的步骤见 `sensor/mpudmp/README.md`。
