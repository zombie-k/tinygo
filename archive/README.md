# archive — 历史工程代码

本目录保存 2026-11-22/2026-11-23 重构前的实验、备份与未使用的工程代码，**仅作历史参考，不参与当前固件构建与测试**。

- 保留原相对路径（例如 `archive/test/`、`archive/pkg/ioctrl/`、`archive/host/pi4b/`）。
- 根目录旧二进制 `cmd`、`uart` 也归档在此。
- 目录内文件不保证可编译；它们引用的旧包路径可能已变化。
- `archive/go.mod` 将本目录隔离为独立模块，避免根目录的 `go test ./...` / `go build ./...` 误入。

当前活跃代码：

```
app/stm32/akeman
app/stm32/arcade
drivers/motor
drivers/tracking
drivers/sonar
drivers/imu
drivers/gamepad
drivers/oled
pkg/car
pkg/protocol
pkg/pid
pkg/encoder
pkg/device
pkg/dwt
pkg/tool
host/link
host/ioctrl
host/gui
```

2026-11-23 驱动层重写后新归档的路径（均由根目录 `drivers/*` 取代）：

- `archive/sensor/motor/l298n.go`（旧 L298N；新实现 `drivers/motor/tb6612.go`）
- `archive/sensor/tracking/track.go`（新实现 `drivers/tracking`）
- `archive/sensor/ultrasonic/hcsr04.go`（新实现 `drivers/sonar`）
- `archive/sensor/mpu6050/*`（新实现 `drivers/imu`）
- `archive/pkg/remote/playstation.go`（新实现 `drivers/gamepad`）
- `archive/pkg/display/oled.go`（新实现 `drivers/oled`）

原混合包中的未使用文件此前已移入本目录：

- `archive/sensor/motor/{motor,spec}.go`
- `archive/pkg/display/lcd.go`
- `archive/pkg/remote/{ir,keyboard}.go`
- `archive/pkg/encoder/{encoder,optical,software}.go`

活跃包现在只包含入口实际使用的文件，且不再导入 `sensor/*`、`pkg/remote`、`pkg/display`。上述归档文件**不参与** `tinygo build`、`go test ./drivers/...`、`go test ./pkg/...`；本目录中的旧控制器依赖已归档/变化的包路径，单独构建可能失败，仅作历史参考。
