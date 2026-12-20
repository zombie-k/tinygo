# CLAUDE.md — TinyGo 车队（refactor）

- 入口：`firmware/app/akeman`、`firmware/app/arcade`（两套全功能固件，唯一差异为 `CAP_STEER_SERVO`；视觉跟随使用 `MODE_OFFBOARD + CAP_GIMBAL`）
- 已测驱动勿乱改协议时序：`firmware/driver/ps2`、`oled`、`dwt`
- 驱动根目录是 `firmware/driver`（单数）；超声=`sonar`，循迹=`line`
- PS2：`ButtonState` 嵌入 `PlayStation`；`Down`/`Pressed`/`Released`
- 协议：`pkg/protocol`（AA 55 … CRC ED）；遥测见 `telemetry.go`
- 电机：TB6612，`firmware/driver/motor`
- 构建：`./scripts/build.sh`（统一 4KB 栈 `targets/bluepill-4k.json`）；烧录：`./scripts/flash.sh ./firmware/app/akeman`；测试：`./scripts/test.sh`
- 文档：`docs/README.md` 为 canonical 索引
- 旧代码在 `legacy/`，禁止当权威实现
