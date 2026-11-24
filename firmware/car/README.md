# firmware/car

双车共用控制逻辑（纯 Go，可 `go test`）。

| 文件 | 内容 |
|------|------|
| `state.go` | 模式/安全/手动/循迹/混控/**PID**/线误差等（原多个小文件合并） |
| `speed.go` | 编码器速度环 |
| `avoid.go` | 自动避障 FSM |

`state_*_test.go` 测的是 `state.go` 里对应段落，不是缺失的 `pid.go`。
