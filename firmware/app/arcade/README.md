# Arcade 差速底盘伞形目录

本目录收口所有无前轮转向舵机的差速（`STEER_ARCADE`）底盘固件；不使用 `-tags`，每个变体保留各自独立可编译的 `package main` 子目录，共用 [`firmware/internal/apprun`](../../internal/apprun) 单一运行时底座并通过编译期常量 `caps` 裁剪外设。

| 子目录 | 产物 | 定位 | 编码器 | IMU / IR / AutoAvoid | 默认模式 |
|---|---|---|---|---|---|
| [`enc/`](enc/README.md) | `/tmp/arcade-enc.elf` | 差速编码器闭环版（原 `arcade`） | TIM2/TIM3 闭环 | 无（DCE 裁剪） | `MODE_RC` |
| [`tt/`](tt/README.md) | `/tmp/arcade-tt.elf` | 两轮 TT 马达开环版（原 `tt`） | 无（10ms 开环斜坡） | 有（含航向保持 PID） | `MODE_RC` |

未来新增履带车等差速变体时，只需新增独立子目录（如 `firmware/app/arcade/track/`）声明 `caps` 与标定即可，无需修改公共底座或 `scripts/flash.sh`（自动匹配 `*firmware/app/*` 使用 4KB 栈）。

## 构建 / 烧录

```bash
./scripts/build.sh
./scripts/flash.sh ./firmware/app/arcade/enc
./scripts/flash.sh ./firmware/app/arcade/tt
```
