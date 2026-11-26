# examples/motor_calib — TB6612 极性 / 死区标定

按 `docs/motor-calibration.md` 分阶段驱动，方便填 `motor.Calib`：
`InvertLeft` / `InvertRight` / `SwapLR` / `Deadzone`。

**必须架起车轮。** 改 `main.go` 顶部 `calib` 后重新烧录验证，再复制到
`firmware/app/akeman/config.go` 或 `firmware/app/arcade/config.go` 的 `motorCalib`。

## 烧录

```bash
tinygo flash -target=bluepill ./firmware/examples/motor_calib
./scripts/flash.sh ./firmware/examples/motor_calib
```

## 阶段

1. 仅左 / 仅右 +30 → 面对车头应前进  
2. 双轮 ±40 → 同向核对  
3. 指令 (40,0)/(0,40) → 动错边则 `SwapLR`  
4. 低速 1…8 → 记下刚好停转值作 `Deadzone`  

OLED + UART 会显示当前阶段与抄写用的 `motor.Calib{...}` 模板。

冒烟（非标定）见 `examples/motor`。
