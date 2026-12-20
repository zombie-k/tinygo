# STM32 生产固件规则（与 AGENTS.md 保持一致）

- Target：四套固件统一使用 `./targets/bluepill-4k.json`（4KB 主栈），勿直接用 `-target=bluepill`（2KB 默认栈）。
- 正式入口：`firmware/app/akeman`、`firmware/app/arcade/enc`、`firmware/app/arcade/tt`、`firmware/app/follow`。
- 引脚以 `firmware/board/board.go`（`board.PCB`）为唯一真相（全车共板，`Tracking5=PC14`，`EncL=TIM2 PA0/PA1`，`EncR=TIM3 PA6/PA7`，`AIN1=PB14`，`AIN2=PB15`）。
- 共享运行时与看门狗在 `firmware/internal/apprun`、`firmware/board/iwdg`。
- 驱动包名：`firmware/driver/{motor,servo,ps2,oled,sonar,line,mpu6050,encoder,i2cbus,dwt}`（单数 `driver`，`sonar`/`line`）。
- 已测勿毁：`firmware/driver/ps2/playstation.go`、`firmware/driver/{oled,dwt}` 时序/DMA 行为。
- 协议单一真相源：`pkg/protocol/schema.json`（修改后跑 `python3 scripts/gen-protocol.py --check`）。
- 修改后运行：`./scripts/build.sh` 与 `./scripts/test.sh`。
