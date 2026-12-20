# 电机标定（TB6612 / L298N）

控制层输出的轮速约定：**正数前进、负数后退、0 滑行**，范围 `[-100, 100]`。
接线或减速箱装反时，只改 `motor.Calib`（整车在 `firmware/app/akeman/config.go` /
`firmware/app/arcade/{enc,tt}/config.go` 的 `motorCalib`；示例在 `NewTB6612`/`NewL298N` 参数里），
不要改混控符号。

驱动选择：PCB V2 默认 TB6612（`NewTB6612`，PWM **20 kHz**）；L298N 用 `NewL298N`
（默认 1 kHz，过钝可改 `PERIOD_100HZ`）。二者共用 `Direction`/`Duty`/`Calib`。

## TinyGo 节拍与 TIM4（必读）

本板电机 PWM 占用 **TIM4**（PB8/PB9）。TinyGo 默认也用 TIM4 做 `time.Sleep`
节拍。未打补丁时，`NewTB6612` 的 `Configure` 会覆盖节拍 → Sleep 明显偏短
（例如 `Sleep(5s)` 不到 1s）甚至像卡死。早期 bisect 把这误判成「20kHz 有问题」。

```bash
# 每个 TinyGo 安装/升级后执行一次（需要写权限）
sudo ./scripts/patch-tinygo-f103-tick.sh
```

补丁把节拍改到空闲的 **TIM1**。烧录后用秒表核对 `examples/motor` 里的 Sleep。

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

1. **推荐标定例程**：烧录 `firmware/examples/motor_calib`（OLED+UART 分阶段提示）。
   手柄开环冒烟用 `firmware/examples/motor`（PS2+OLED，START 解锁）；L298N 用
   `firmware/examples/motor_l298n`（按实际改 ENA/ENB/INx）。TB6612 确认 STBY：
   PCB V2 默认硬件上拉，`HasSTBY=false`。
2. `motor_calib` 会依次：仅左 / 仅右正转 → 双轮正反转 → 左右指令隔离 → 低速爬行。
   面对车头按提示改本例顶部 `calib`（或整车 `motorCalib`）：
   - 左轮转错方向 → `InvertLeft=true`
   - 右轮转错方向 → `InvertRight=true`
   - 命令左边却动右边 → `SwapLR=true`（对调后再看是否还要 Invert）
3. 小油门仍慢慢转：把 `Deadzone` 调到刚好停转的最小值（例程阶段 5 会扫 1…8）。
4. 改完 `calib` 再烧 `motor_calib` 确认，然后复制到两车 `config.go` 并烧整车固件。
   闭环速度环的 `EncoderSignL/R`、`MaxPulsesL/R` 是另一套标定（手推前进看计数符号；
   开环满速读 50ms 脉冲），见 `examples/encoder` 与 `docs/known-limitations.md`。
