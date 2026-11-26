# firmware/app/follow

行人跟随的差速固件。组装现有的 TB6612、超声、红外、PS2 和 PCA9685，不替换 `akeman`、`arcade`、`tt`。

云台俯仰在 PCA9685 通道 0，水平通道 2 锁在中位，超声舵机通道 1 锁在正前方。前进门控在本目录的 `gate.go`，不改 `firmware/control/link.go`。

```bash
go test ./firmware/app/follow/ -count=1
./scripts/flash.sh ./firmware/app/follow
```

说明见 [`docs/person-follow.md`](../../../docs/person-follow.md)。这套固件还没有上过车。
