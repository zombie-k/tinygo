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

混合包中仍有少量未被两个入口使用的旧文件（例如 `sensor/motor/motor.go`、
`pkg/display/lcd.go`、`pkg/remote/ir.go`、`pkg/remote/keyboard.go`），
它们保留在原包内以免拆包破坏构建，文档中标记为遗留。
