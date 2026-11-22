# 编译双车固件（构建 / 尺寸 / 测试 / 烧录）

在仓库根目录执行。

## 构建 + 尺寸

```bash
tinygo build -target=bluepill -size short -o /tmp/akeman.elf ./firmware/akeman
tinygo build -target=bluepill -size short -o /tmp/arcade.elf ./firmware/arcade
```

预算：Flash ≤63,000B、RAM ≤12,288B。2026-11-22 基线：AkeMan 32,696/4,316；
Arcade 62,408/6,060（Flash 余量仅 592B）。

## Host 单元测试

```bash
go test -count=1 \
  ./firmware/internal/control \
  ./firmware/internal/comm \
  ./pkg/protocol \
  ./pkg/textfmt \
  ./firmware/internal/drivers/oled/fb \
  ./firmware/internal/drivers/servo \
  ./firmware/internal/drivers/mpu6050 \
  ./firmware/internal/drivers/ps2/buttons
```

## 上位机

```bash
go build ./host/ioctl ./host/pi4b ./host/gamepad
python3 -m unittest discover -s host/gui -p 'test_*.py'
```

## 烧录（SWD，一次一辆车）

```bash
tinygo flash -target=bluepill ./firmware/akeman
# 或
tinygo flash -target=bluepill ./firmware/arcade
```

## 报告

- 逐条给出命令与 exit code；失败时贴完整编译错误。
- 贴出两车 `code/data/bss/flash/ram` 尺寸并对照预算；Arcade 余量告警必须说明。
- 只在实车执行后报告实车结果；构建/测试通过不等于实车验证。
