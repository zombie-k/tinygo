# host 修复报告（comments audit 后续）

- 日期：2026-11-23
- 范围：仅 `host/**`；未改固件
- 依据：`.superpowers/comment-audit/host.md` 发现的问题 3、4、8
- 提交：`fix(host): preserve queued frames and add GUI Link/arm controls`

## 1. `host/internal/link/link.go`：一次读取中的多余帧不再丢弃

- `Conn` 新增 `pending []protocol.Frame` 待取帧队列，上限 `maxPending = 32`，
  超出时丢弃最旧帧（drop-oldest），内存有界。
- 新增内部辅助：`queueFrame`（入队/丢旧）、`takePending`（FIFO 出队）、
  `takeMatching`（按 TypeRsp + Dev + Cmd + Seq 查找并移除匹配响应，其余帧
  保持相对顺序）。
- `Request`：先查待取队列，命中则直接返回且不再发帧；未命中才 `Send` 并读
  串口。一次读取中解码出的全部帧都会处理：匹配帧返回，其余帧入队。
  `c.timeout` / `ErrTimeout` 语义保持不变。
- `Poll`：队列非空立即返回队首帧（不读串口）；否则读一次串口，把解出的
  全部帧入队并返回第一帧，其余留给后续调用；窗口到期仍无帧返回 `ok=false`。
- 注释同步更新为中文，说明队列来源、上限、丢旧策略和请求/轮询语义。

### 新增测试 `host/internal/link/link_test.go`

假 `serial.Port` 的 `Read` 一次返回两帧拼接字节，覆盖：

1. `TestPollQueuesFramesFromSingleRead`：两次 `Poll` 都成功取到两帧，且第二次
   不再读串口（`reads == 1`）。
2. `TestRequestQueuesNonMatchingFrames`：一次读取先解出遥测、再解出匹配响应；
   `Request` 返回响应，遥测保留给后续 `Poll`。
3. `TestRequestTakesPendingResponseBeforeSending`：队列中已有匹配响应时不再
   写帧/读串口。
4. `TestPendingQueueDropsOldest`：超过 32 帧后丢弃最旧帧。
5. `TestRequestTimesOut`：无匹配响应时仍按 `timeout` 返回 `ErrTimeout`。

## 2. GUI Link/Arm 控制与结果码

`host/gui/ui.py`、`host/gui/pid.py`：

- 连接栏新增 **Link** 按钮（`System.SetMode`，载荷 `bytes([MODE_LINK])`）和
  **Arm** 按钮（`System.SetReady`，载荷 `b"\x01"`）；`pid.py` 原有
  STOP/DISARM 保留，`ui.py` 原有 STOP 保留。
- 连接栏新增 `Result:` 标签；`handle_frame` 对 `TYPE_RSP` 读取
  `payload[0]`，通过 `proto.RESULT_NAMES` 映射（未知码显示
  `UNKNOWN(n)`，空载荷显示 `(empty)`），用 `root.after(0, ...)` 回主线程
  更新；遥测处理保持不变。仅展示最新响应，不等待、不匹配请求。
- 模块 docstring 删除“GUI 没有 Link/arm 按钮”的描述，改为：驱动需按
  **Link → Arm** 顺序操作，STOP 任何状态可用，结果码显示在连接栏。
- PID 增益仍为 `struct.pack('>hhh')` 三个 int16，未改动。

## 3. `host/gui/simulator.py`

文件头中文说明已存在并保留：历史 9 字节 PS2 演示帧
（`AA 55 LX LY RX RY BTN1 BTN2 0xCC`），不兼容当前 `pkg/protocol`；
未删除。

## 4. `host/README.md`

- 工具表：GUI 行改为“Link/Arm/STOP 控制、结果码显示”；simulator 行明确
  “历史 9 字节 PS2 模拟器演示（不兼容当前协议；仅存档）”。
- GUI 章节删除“GUI 没有 Link/arm 按钮”，改为说明 Link → Arm 顺序、STOP
  始终可用、`Result:` 标签展示最新结果码（不匹配/不等待响应）。

## 验证（仓库根目录）

```
$ gofmt -l host
（无输出）

$ go build ./host/ioctl ./host/pi4b ./host/gamepad
（成功）

$ go test -count=1 -v ./host/internal/link
=== RUN   TestPollQueuesFramesFromSingleRead
--- PASS: TestPollQueuesFramesFromSingleRead (0.00s)
=== RUN   TestRequestQueuesNonMatchingFrames
--- PASS: TestRequestQueuesNonMatchingFrames (0.00s)
=== RUN   TestRequestTakesPendingResponseBeforeSending
--- PASS: TestRequestTakesPendingResponseBeforeSending (0.00s)
=== RUN   TestPendingQueueDropsOldest
--- PASS: TestPendingQueueDropsOldest (0.00s)
=== RUN   TestRequestTimesOut
--- PASS: TestRequestTimesOut (0.02s)
PASS
ok  	github.com/zombie-k/tinygo/host/internal/link	0.023s

$ python3 -m py_compile host/gui/ui.py host/gui/pid.py host/gui/protocol.py host/gui/simulator.py
（成功）

$ python3 -m unittest discover -s host/gui -p 'test_*.py'
..................
Ran 18 tests in 0.002s

OK
```

另用 stub 替代 pyserial/matplotlib，对 `ui.py`、`pid.py` 的 `handle_frame`
做冒烟验证：`OK` / `NOT_ARMED` / 空载荷三种响应均正确更新 `Result:` 标签，
遥测分支未被改动。
