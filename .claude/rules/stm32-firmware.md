# STM32 双车固件规则

- Target：`bluepill`（STM32F103C8T6）。
- 正式入口仅 `app/stm32/akeman` 与 `app/stm32/arcade`。
- 引脚以 `pkg/board` 为准；AkeMan `Tracking5=PC1`，Arcade `Tracking5=PC14`。
- 舵机脉宽/角度用 `pkg/servoctrl`，勿再复制 Min/MaxPulse 常量到入口。
- PS2 用 `pkg/remote`；OLED 用 `pkg/display`。
- 修改后运行：`tinygo build -target=bluepill ./app/stm32/<car>`。
- 实验目录可引用学习，禁止未经说明的大规模搬迁/删除。
