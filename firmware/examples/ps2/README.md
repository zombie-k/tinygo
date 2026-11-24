# examples/ps2 — PS2 手柄 + DMA OLED 调试

驱动：`firmware/drivers/ps2`（PS2X 移植）+ `firmware/drivers/oled`。

内容对齐主仓已板测的 `examples/ps2`：握手 / 轮询 / 按键摘要（含 L3!/R3! 边沿）/
摇杆 / READ FAIL→RECONFIG / FlushAsync + 偶发 `i2cbus.RunControl`。

## 接线

| 功能 | 引脚 |
|------|------|
| PS2 CLK / ATT / CMD / DAT | PA5 / PA4 / PA3 / PA2 |
| OLED I2C1 SCL/SDA | PB6 / PB7，地址 0x3C |
| UART1 | 115200 |
| LED | PC13 |

## 烧录

```bash
./firmware/examples/ps2/flash.sh
# 或
./scripts/flash.sh ./firmware/examples/ps2
```

## 预期

1. OLED：`PS2 scan` → 成功则 `PAD OK` + 类型名  
2. 轮询：第 0 行 `OK …`；第 1 行按下的键；第 2/3 行左右摇杆归一化值  
3. 拔掉/干扰：`READ FAIL` 计数，连续失败会 `RECONFIG`  
4. 无手柄：快闪 LED，屏显 `NO PAD`  
5. UART 同步打印 `ps2: …`
