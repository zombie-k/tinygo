# archive — 历史工程代码

本目录保存 2026-11-22 重构前的实验、备份与未使用的工程代码，**仅作历史参考，不参与当前固件构建与测试**。

- 保留原相对路径（例如 `archive/test/`、`archive/pkg/ioctrl/`、`archive/host/pi4b/`）。
- 根目录旧二进制 `cmd`、`uart` 也归档在此。
- 目录内文件不保证可编译；它们引用的旧包路径可能已变化。
- `archive/go.mod` 将本目录隔离为独立模块，避免根目录的 `go test ./...` / `go build ./...` 误入。

当前活跃代码：

```
app/stm32/akeman
app/stm32/arcade
pkg/car
pkg/protocol
pkg/pid
pkg/encoder
pkg/device
pkg/display
pkg/dwt
pkg/remote
pkg/tool
sensor/motor
sensor/tracking
sensor/ultrasonic
sensor/mpu6050
host/link
host/ioctrl
host/gui
```

原混合包中的未使用文件已全部移入本目录：

- `archive/sensor/motor/{motor,spec}.go`
- `archive/pkg/display/lcd.go`
- `archive/pkg/remote/{ir,keyboard}.go`
- `archive/pkg/encoder/{encoder,optical,software}.go`

活跃包现在只包含入口实际使用的文件。注意：`archive/sensor/motor` 的旧控制器
依赖活跃的 `sensor/motor.L298N`，单独构建会失败，仅作历史参考。
