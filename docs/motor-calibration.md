# 电机标定（TB6612）

控制层输出的轮速约定：**正数前进、负数后退、0 滑行**，范围 `[-100, 100]`。
接线或减速箱装反时，只改 `firmware/akeman/config.go` / `firmware/arcade/config.go` 里的 `motorCalib`，不要改混控符号。

```go
var motorCalib = motor.Calib{
    InvertLeft:  false, // 左轮前进方向反了就改 true
    InvertRight: false, // 右轮前进方向反了就改 true
    SwapLR:      false, // 左右电机接反了就改 true
    Deadzone:    0,     // 低速爬行时设 3～8
}
```

`SetSpeed` 应用顺序：先 `SwapLR`，再左右取反，再死区，最后限幅。

## 实车步骤（必须架起车轮）

1. 烧录 `firmware/examples/motor`。确认 STBY：PCB V2 默认硬件上拉，`HasSTBY=false`；电机完全不转时先查 STBY 是否接到 GPIO。
2. 示例会正转 → 滑行 → 反转 → 刹车。面对车头：
   - 左轮转错方向 → `InvertLeft=true`
   - 右轮转错方向 → `InvertRight=true`
   - 命令左边却动右边 → `SwapLR=true`（对调后再看是否还要 Invert）
3. 小油门仍慢慢转：把 `Deadzone` 调到刚好停转的最小值。
4. 再烧整车固件。闭环速度环的 `EncoderSignL/R`、`MaxPulsesL/R` 是另一套标定（手推前进看计数符号；开环满速读 50ms 脉冲），见 `docs/known-limitations.md`。

## 烧录注意

本机若装了 OpenCV，必须清掉 `CGO_*`，否则 TinyGo 0.44 会编坏标准库：

```bash
./scripts/flash.sh ./firmware/akeman
./scripts/flash.sh ./firmware/examples/motor
```
