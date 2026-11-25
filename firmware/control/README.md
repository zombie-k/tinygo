# firmware/car

双车共用控制逻辑（同一 `package car`，可 `go test`）。  
扁平指**没有深层目录/框架套娃**；按职责拆多个 `.go`，比糊进一个大文件更好读。

| 文件 | 内容 |
|------|------|
| `types.go` | Mode / Inputs / DriveFrame / State / Config |
| `mode.go` | `Update` 入口、按键、模式分发 |
| `safety.go` | 武装 / 失联 / 急停 / `ApplySafety` |
| `manual.go` / `link.go` / `tracker.go` | 各模式输出 |
| `line.go` / `pid.go` / `math.go` | 循迹误差、PID、混控与舵机脉宽 |
| `speed.go` | 编码器速度环 |
| `avoid.go` | 自动避障 FSM |

`*_test.go` 与上表同名源文件对应。
