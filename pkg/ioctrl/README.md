# pkg/ioctrl — 小车 ↔ 上位机 UART 协议

固定 **22 字节**帧，`115200 8N1`。

## 帧格式

```
55 | AA/AB/AC | Type | Cmd | Payload[16] | XOR | ED
```

| Magic1 | 方向 |
|--------|------|
| `AA` | Host → Device 请求 |
| `AB` | Device → Host 响应 / **周期遥测推送** |
| `AC` | Device → Host 错误 |

Checksum = `XOR(buf[2:20])`（Type+Cmd+Payload）。

## 遥测 Payload v1（`DevSensorTelemetry` + `TeleCmdPush`）

| 偏移 | 字段 | 类型 |
|------|------|------|
| 0 | DistMM | u16 mm |
| 2 | YawCenti | i16 0.01° |
| 4 | EncLeft | i16 |
| 6 | EncRight | i16 |
| 8 | DigitalMask | u32（`Bit*`） |
| 12 | Flags | u16（低 4 bit=layout=1） |
| 14 | Seq | u16 |

状态仓在 `pkg/device.SensorHub`；本包只负责编解码。

## 主机解析示例

```go
p := ioctrl.NewParser()
ok, pkt := p.Feed(b)
if ok && pkt.Type == ioctrl.DevSensorTelemetry {
    t := ioctrl.UnmarshalTelemetry(pkt.Payload[:])
}
// 发舵机：
raw := ioctrl.NewServoSetAngle(0, 90).SerializeRequest()
```
